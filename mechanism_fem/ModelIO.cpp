#include "ModelIO.h"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace mech {

// 解析模型文件中的平移或转角自由度名称。
static Dof readDof(const std::string& name) {
    if (name == "ux") return Dof::Ux;
    if (name == "uy") return Dof::Uy;
    if (name == "rz") return Dof::Rz;
    throw std::invalid_argument("未知的自由度名称：" + name);
}

// 逐行读取通用机构模型，并在完成后执行统一输入校验。
Model readModelFile(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("无法打开模型文件：" + path);
    Model model;
    std::string line;
    int lineNumber = 0;
    while (std::getline(input, line)) {
        ++lineNumber;
        const size_t comment = line.find('#');
        if (comment != std::string::npos) line.resize(comment);
        std::istringstream in(line);
        std::string command;
        if (!(in >> command)) continue;
        try {
            if (command == "node") {
                Node node;
                if (!(in >> node.id >> node.part >> node.x >> node.y) ||
                    !model.nodes.emplace(node.id, node).second)
                    throw std::invalid_argument("节点记录无效或编号重复");
            } else if (command == "frame2d") {
                Element element;
                int a, b;
                element.type = "frame2d";
                if (!(in >> element.id >> element.part >> a >> b >> element.young >>
                      element.area >> element.inertia >> element.density) ||
                    !model.elements.emplace(element.id, Element{element.id, element.part,
                        element.type, {a, b}, element.young, element.area,
                        element.inertia, element.density}).second)
                    throw std::invalid_argument("平面梁记录无效或编号重复");
            } else if (command == "element") {
                Element element;
                int nodeCount;
                if (!(in >> element.id >> element.part >> element.type >> nodeCount) ||
                    nodeCount < 1 || nodeCount > 64)
                    throw std::invalid_argument("通用单元记录头无效");
                for (int i = 0; i < nodeCount; ++i) {
                    int node;
                    if (!(in >> node)) throw std::invalid_argument("通用单元记录缺少节点编号");
                    element.nodes.push_back(node);
                }
                std::string parameter;
                while (in >> parameter) {
                    const size_t equal = parameter.find('=');
                    if (equal == std::string::npos || equal == 0 || equal + 1 == parameter.size())
                        throw std::invalid_argument("单元参数必须采用“名称=数值”的格式");
                    const std::string name = parameter.substr(0, equal);
                    const std::string raw = parameter.substr(equal + 1);
                    size_t consumed = 0;
                    double value;
                    try { value = std::stod(raw, &consumed); }
                    catch (const std::invalid_argument&) {
                        throw std::invalid_argument("单元参数“" + name + "”不是有效数字：" + raw);
                    }
                    catch (const std::out_of_range&) {
                        throw std::out_of_range("单元参数“" + name + "”超出数值范围：" + raw);
                    }
                    if (consumed != raw.size() || !element.parameters.emplace(name, value).second)
                        throw std::invalid_argument("单元参数无效或名称重复");
                }
                if (element.type == "frame2d") {
                    auto required = [&](const char* name) {
                        const auto found = element.parameters.find(name);
                        if (found == element.parameters.end())
                            throw std::invalid_argument(std::string("平面梁缺少参数：") + name);
                        return found->second;
                    };
                    element.young = required("E");
                    element.area = required("A");
                    element.inertia = required("I");
                    element.density = element.parameters.count("density") ?
                        element.parameters.at("density") : 0.0;
                }
                if (!model.elements.emplace(element.id, element).second)
                    throw std::invalid_argument("单元编号重复");
            } else if (command == "pin") {
                Connection connection;
                // pin 连接编号 构件1 节点1 构件2 节点2 [构件3 节点3 ...]
                connection.type = ConnectionType::Pin2D;
                if (!(in >> connection.id))
                    throw std::invalid_argument("铰链编号无效");
                while (in >> std::ws && !in.eof()) {
                    Port port;
                    if (!(in >> port.part >> port.node))
                        throw std::invalid_argument("铰链端口必须成对指定构件和节点编号");
                    connection.ports.push_back(port);
                }
                if (connection.ports.size() < 2)
                    throw std::invalid_argument("平面铰至少需要两个端口");
                if (!model.connections.emplace(connection.id, connection).second)
                    throw std::invalid_argument("连接编号重复");
            } else if (command == "support") {
                Connection connection;
                int part, node;
                connection.type = ConnectionType::Support;
                if (!(in >> connection.id >> part >> node))
                    throw std::invalid_argument("支座输入无效");
                connection.ports = {{part, node}};
                std::string name;
                while (in >> name) connection.dofs.push_back(readDof(name));
                if (!model.connections.emplace(connection.id, connection).second)
                    throw std::invalid_argument("连接编号重复");
            } else if (command == "fix") {
                Connection connection;
                int part, node;
                std::string name;
                connection.type = ConnectionType::Prescribed;
                if (!(in >> connection.id >> part >> node >> name >> connection.value))
                    throw std::invalid_argument("规定位移自由度输入无效");
                connection.ports = {{part, node}};
                connection.dofs = {readDof(name)};
                if (!model.connections.emplace(connection.id, connection).second)
                    throw std::invalid_argument("连接编号重复");
            } else if (command == "load") {
                NodalLoad load;
                std::string name;
                if (!(in >> load.part >> load.node >> name >> load.value))
                    throw std::invalid_argument("载荷输入无效");
                load.dof = readDof(name);
                model.loads.push_back(load);
            } else if (command == "acc") {
                int part, node;
                double value;
                std::string name;
                if (!(in >> part >> node >> name >> value) ||
                    !model.knownAcceleration.emplace(DofKey{node, readDof(name)}, value).second)
                    throw std::invalid_argument("加速度输入无效或重复");
                if (!model.nodes.count(node) || model.nodes.at(node).part != part)
                    throw std::invalid_argument("加速度记录与节点所属构件不一致");
            } else if (command == "gravity") {
                if (!(in >> model.gravityX >> model.gravityY))
                    throw std::invalid_argument("重力加速度输入无效");
            } else if (command == "rigidbody") {
                RigidBodyLoad body;
                if (!(in >> body.part >> body.nodeA >> body.nodeB >> body.mass >>
                      body.cgX >> body.cgY >> body.inertiaZ >> body.accelerationX >>
                      body.accelerationY >> body.angularAcceleration))
                    throw std::invalid_argument("刚体惯性载荷输入无效");
                model.rigidBodyLoads.push_back(body);
            } else {
                throw std::invalid_argument("未知的模型指令：" + command);
            }
            std::string extra;
            if (in >> extra) throw std::invalid_argument("记录末尾存在多余字段");
        } catch (const std::exception& ex) {
            throw std::invalid_argument("模型文件行号 " + std::to_string(lineNumber) + ": " + ex.what());
        }
    }
    model.validate();
    return model;
}

}  // 命名空间结束
