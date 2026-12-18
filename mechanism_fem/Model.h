#pragma once

#include <map>
#include <string>
#include <vector>

namespace mech {

enum class Dof { Ux, Uy, Rz };

struct DofKey {
    int node = 0;
    Dof dof = Dof::Ux;
    bool operator<(const DofKey& other) const;
    bool operator==(const DofKey& other) const;
};

struct Node {
    int id = 0;
    int part = 0;
    double x = 0.0;
    double y = 0.0;
};

struct Element {
    int id = 0;
    int part = 0;
    std::string type;
    std::vector<int> nodes;
    double young = 0.0;
    double area = 0.0;
    double inertia = 0.0;
    double density = 0.0;
    std::map<std::string, double> parameters;  // 单元适配器使用的具名数值参数
};

struct Port {
    int part = 0;
    int node = 0;
};

enum class ConnectionType { Pin2D, Support, Prescribed };

struct Connection {
    int id = 0;
    ConnectionType type = ConnectionType::Pin2D;
    std::vector<Port> ports;
    std::vector<Dof> dofs;
    double value = 0.0;
};

struct NodalLoad {
    int part = 0;
    int node = 0;
    Dof dof = Dof::Ux;
    double value = 0.0;
};

// 已知姿态下的刚体等效合力；位置和加速度均以全局坐标描述。
// 位置及加速度对应质心，转动惯量为绕质心的惯量。
struct RigidBodyLoad {
    int part = 0;
    int nodeA = 0;
    int nodeB = 0;
    double mass = 0.0;
    double cgX = 0.0;
    double cgY = 0.0;
    double inertiaZ = 0.0;
    double accelerationX = 0.0;
    double accelerationY = 0.0;
    double angularAcceleration = 0.0;
};

struct Model {
    std::map<int, Node> nodes;
    std::map<int, Element> elements;
    std::map<int, Connection> connections;
    std::vector<NodalLoad> loads;
    std::vector<RigidBodyLoad> rigidBodyLoads;
    std::map<DofKey, double> knownAcceleration;  // 当前姿态的已知刚体加速度
    double gravityX = 0.0;
    double gravityY = 0.0;

    void validate() const;
};

const char* dofName(Dof dof);

}  // 命名空间结束
