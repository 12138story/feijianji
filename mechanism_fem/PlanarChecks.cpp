#include "PlanarRun.h"
#include "PlanarLoads.h"
#include "MatrixDiagnostics.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace mech {
// 两组连杆与摇杆共用曲柄销 P。机架在 R 和 S 处分别支承两根摇杆。
adams::Model sixBarExample() {
    adams::Model m;
    m.addPart("机架",true,0,{},{},{});
    auto link=[&](const char* name,double x,double y) {
        auto& part=m.addPart(name,false,.04,{x,y,0},{30,31,60},{});
        part.segments=3;
    };
    link("输入杆",25,0);
    link("上连杆",95,40);
    link("上摇杆",140,40);
    link("下连杆",95,-40);
    link("下摇杆",140,-40);
    auto pin=[&](const char* name,const char* i,const char* j,double x,double y){
        m.addRevolute(name,i,{x,y,0},j,{x,y,0});
    };
    pin("O","输入杆","机架",0,0);
    pin("P","输入杆","上连杆",50,0);
    m.addPort("P","下连杆",{50,0,0});
    pin("Q","上连杆","上摇杆",140,80);
    pin("R","上摇杆","机架",140,0);
    pin("T","下连杆","下摇杆",140,-80);
    pin("S","下摇杆","机架",140,0);
    m.addMotion("O","60d*time");
    return m;
}

void checkPlanar() {
    checkMatrixDiagnostics();
    checkLoads();
    auto m=sixBarExample();
    const ElementRegistry registry;
    auto frames=solveMotion(m,{0,6,60});
    double peak=0;
    for(const auto& f:frames) {
        auto mesh=buildMesh(m,f);
        if(mesh.model.elements.size()!=15) throw std::runtime_error("六杆网格数量错误");
        const auto r=analyze(mesh.model,registry);
        for(auto d:{Dof::Ux,Dof::Uy}) {
            double sum=0;
            for(size_t side=0;side<3;++side) {
                double v=reactionValue(r.reactions,m.joint("P").ID,side,d);
                sum+=v;
                if(side==2) peak=std::max(peak,std::abs(v));
            }
            if(std::abs(sum)>1e-8) throw std::runtime_error("共铰反力不平衡");
        }
    }
    if(peak<1e-5) throw std::runtime_error("新增端口未受力");
    m.MOTIONS.clear();
    try { solveMotion(m,{0,1,2}); }
    catch(const std::invalid_argument&) {
        std::cout<<"六杆整周、三端口平衡、网格、载荷、矩阵及缺驱动校核通过\n";
        return;
    }
    throw std::runtime_error("缺少驱动时应拒绝计算");
}
}
