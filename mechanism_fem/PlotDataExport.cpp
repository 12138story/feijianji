// 制图数据导出：将节点、端口与校核明细整理成每时刻一行的分类CSV。
// VS位置：FourBarTest → 07 数据导出；使用说明见同组 Origin制图说明.md。
#include "PlotDataExport.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace mech {
namespace {
namespace fs=std::filesystem;
using Row=std::vector<std::string>;
using Data=std::vector<Row>;
Row split(const std::string& line) {
    Row row; std::string cell; bool quoted=false;
    for(size_t i=0;i<line.size();++i) {
        char c=line[i];
        if(c=='"') {
            if(quoted && i+1<line.size() && line[i+1]=='"') {cell+='"';++i;}
            else quoted=!quoted;
        } else if(c==',' && !quoted) {row.push_back(cell);cell.clear();}
        else cell+=c;
    }
    if(quoted) throw std::runtime_error("CSV引号不匹配");
    if(!cell.empty() && cell.back()=='\r') cell.pop_back();
    row.push_back(cell);return row;
}
Data read(const fs::path& p) {
    std::ifstream in(p,std::ios::binary);if(!in)throw std::runtime_error("无法读取 "+p.u8string());
    Data d;std::string line;
    while(std::getline(in,line)) {
        if(d.empty() && line.compare(0,3,"\xef\xbb\xbf")==0)line.erase(0,3);
        if(line.empty())continue;
        auto r=split(line);
        if(!d.empty() && r.size()!=d[0].size())throw std::runtime_error("CSV列数不齐 "+p.u8string());
        d.push_back(std::move(r));
    }
    if(!in.eof()||d.empty())throw std::runtime_error("CSV读取失败 "+p.u8string());
    return d;
}
size_t column(const Row& header,const std::string& key) {
    auto it=std::find(header.begin(),header.end(),key);
    if(it==header.end())throw std::runtime_error("CSV缺少字段 "+key);
    return size_t(it-header.begin());
}
double number(const std::string& s) {
    size_t used;double x=std::stod(s,&used);
    if(used!=s.size() || !std::isfinite(x))throw std::runtime_error("无效CSV数值 "+s);
    return x;
}
void row(std::ostream& s,const Row& r) {
    for(size_t i=0;i<r.size();++i){if(i)s<<',';s<<std::quoted(r[i],'"','"');}s<<'\n';
}
std::string safe(std::string name) {
    for(char& c:name)if(c=='/'||c=='\\'||c==':'||c=='*'||c=='?'||c=='"'||c=='<'||c=='>'||c=='|')c='_';
    if(name.empty())name="未命名";
    if(name.size()>120)name.resize(120); // names below also carry an ordinal, preventing collisions
    return name;
}
struct Writer {
    fs::path root;std::ofstream index;size_t count=0;
    explicit Writer(const fs::path& p):root(p),index(p/L"00_文件索引.csv",std::ios::binary) {
        if(!index)throw std::runtime_error("无法创建Origin索引");
        index<<"\xef\xbb\xbf";row(index,{"文件","来源","物理量","数据行数","数据列数"});
    }
    void write(const fs::path& rel,const Data& d,const std::string& source,const std::string& quantity) {
        fs::create_directories((root/rel).parent_path());
        std::ofstream out(root/rel,std::ios::binary);out.exceptions(std::ios::badbit|std::ios::failbit);
        out<<"\xef\xbb\xbf";for(const auto& r:d)row(out,r);out.close();
        row(index,{rel.generic_u8string(),source,quantity,std::to_string(d.size()-1),std::to_string(d[0].size()-1)});++count;
    }
};
// Each source record maps to exactly one (time,object). Reject duplicates and missing samples.
void pivot(Writer& w,const fs::path& dir,const wchar_t* source,const wchar_t* folder,
           const Row& keys,const Row& quantities) {
    fs::path file=dir/source;if(!fs::exists(file))return;
    Data d=read(file);if(d.size()==1)return;
    size_t ti=column(d[0],"时间_s");
    std::vector<size_t> ki;for(auto& k:keys)ki.push_back(column(d[0],k));
    std::vector<Row> objects;std::map<Row,size_t> ids;
    std::map<double,std::map<size_t,Row>> times;
    for(size_t i=1;i<d.size();++i){
        Row key;for(auto k:ki)key.push_back(d[i][k]);
        auto it=ids.find(key);
        if(it==ids.end()){size_t n=objects.size();objects.push_back(key);it=ids.emplace(key,n).first;}
        if(!times[number(d[i][ti])].emplace(it->second,d[i]).second)
            throw std::runtime_error("重复时间与对象记录 "+file.u8string());
    }
    for(auto& [t,values]:times)if(values.size()!=objects.size())throw std::runtime_error("时程缺少对象采样 "+file.u8string());
    size_t ordinal=0;
    for(auto& q:quantities) {
        const auto qi=column(d[0],q);Data out;Row header{"时间_s"};
        for(auto& obj:objects){std::string label;for(auto& part:obj){if(!label.empty())label+='_';label+=part;}header.push_back(label+'_'+q);}
        out.push_back(header);
        for(auto& [t,values]:times){Row r{values.at(0)[ti]};for(size_t j=0;j<objects.size();++j){auto v=values.at(j)[qi];number(v);r.push_back(v);}out.push_back(r);}
        // Bound column counts for large meshes while keeping all data directly plottable.
        for(size_t first=1;first<out[0].size();first+=128){
            Data batch;for(auto& r:out){Row b{r[0]};b.insert(b.end(),r.begin()+first,r.begin()+std::min(first+128,r.size()));batch.push_back(b);}
            auto name=std::to_string(++ordinal)+"_"+safe(q)+(out[0].size()>129?"_组"+std::to_string((first-1)/128+1):"")+".csv";
            w.write(fs::path(folder)/fs::u8path(name),batch,file.filename().u8string(),q);
        }
    }
}
void differences(Writer& w,const fs::path& dir) {
    const auto file=dir/L"逐项核验差值.csv";if(!fs::exists(file))return;
    Data d=read(file);if(d.size()==1)return;
    auto t=column(d[0],"时间_s"),key=column(d[0],"核对量");
    auto ref=column(d[0],"参考值"),calc=column(d[0],"本次计算"),delta=column(d[0],"计算减参考"),tol=column(d[0],"绝对容差");
    std::map<std::string,std::map<double,Row>> groups;
    for(size_t i=1;i<d.size();++i)if(!groups[d[i][key]].emplace(number(d[i][t]),d[i]).second)throw std::runtime_error("核验量重复采样");
    Data peaks{{"核对量","最大绝对差","发生时间_s","该点绝对容差","全时程通过"}};
    size_t n=0;
    for(auto& [name,records]:groups){
        Data lines{{"时间_s",name+"_参考值",name+"_本次计算"}};
        Data errors{{"时间_s",name+"_计算减参考",name+"_绝对误差",name+"_正容差",name+"_负容差"}};
        double peak=-1,at=0,limit=0;bool passed=true;
        for(auto& [time,r]:records){
            double e=number(r[delta]),eps=number(r[tol]);number(r[ref]);number(r[calc]);
            if(eps<=0)throw std::runtime_error("核验容差无效");
            if(std::abs(e)>peak){peak=std::abs(e);at=time;limit=eps;}
            passed=passed&&std::abs(e)<=eps;
            lines.push_back({r[t],r[ref],r[calc]});
            std::ostringstream abs;abs<<std::setprecision(17)<<std::abs(e);
            errors.push_back({r[t],r[delta],abs.str(),r[tol],"-"+r[tol]});
        }
        auto stem=std::to_string(++n)+"_"+safe(name);
        w.write(fs::path(L"06_参考对比")/fs::u8path(stem+"_曲线.csv"),lines,file.filename().u8string(),name);
        w.write(fs::path(L"06_参考对比")/fs::u8path(stem+"_误差.csv"),errors,file.filename().u8string(),name);
        auto text=[](double v){std::ostringstream s;s<<std::setprecision(17)<<v;return s.str();};
        peaks.push_back({name,text(peak),text(at),text(limit),passed?"是":"否"});
    }
    w.write(fs::path(L"06_参考对比")/L"峰值误差汇总.csv",peaks,file.filename().u8string(),"误差摘要（查阅用）");
}
}
void exportOrigin(const fs::path& dir) {
    // New output is built before replacing the previous export. Source CSVs remain untouched.
    auto temp=dir/L"Origin制图_生成中";auto dest=dir/L"Origin制图";
    if(fs::exists(temp))throw std::runtime_error("Origin生成中目录已存在，请检查上次错误");
    fs::create_directories(temp);
    {
        Writer w(temp);
        pivot(w,dir,L"节点运动与变形.csv",L"01_节点运动与变形",{"构件","节点"},{"X_m","Y_m","Vx_m_s","Vy_m_s","Ax_m_s2","Ay_m_s2","ux_m","uy_m","rz_rad"});
        pivot(w,dir,L"端口反力.csv",L"02_端口反力",{"铰链","侧","构件","节点"},{"Fx_N","Fy_N","合力_N","作用力矩_Nm"});
        pivot(w,dir,L"构件运动.csv",L"03_构件运动",{"构件"},{"参考点X_mm","参考点Y_mm","转角_rad","角速度_rad_s","角加速度_rad_s2"});
        pivot(w,dir,L"构件平衡校核.csv",L"04_平衡校核",{"构件"},{"质心X_m","质心Y_m","质心Ax_m_s2","质心Ay_m_s2","X残差_N","Y残差_N","质心矩残差_Nm"});
        pivot(w,dir,L"实际外载时程.csv",L"05_外载",{"载荷","构件"},{"全局X_m","全局Y_m","Fx_N","Fy_N","附加力偶_Nm"});
        differences(w,dir);
        std::ofstream guide(temp/L"00_Origin使用说明.txt",std::ios::binary);
        guide<<"\xef\xbb\xbf每份时程表第一列为时间，请在Origin设为X，其余列设为Y。\n"
              "每行一个时刻，同一文件采用同一物理量与单位。列名注明构件、节点或端口，无需筛选。\n"
              "节点列超过128时分组输出，保持同一时间轴。表头为UTF-8，数据保留原始数值。\n"
              "参考对比按核对量分文件，曲线表含参考与计算，误差表含有符号差值、绝对误差和正负容差。\n"
              "峰值误差汇总是查阅表。跨软件验证范围仍以原核验摘要为准。\n"
              "参考对比仅在逐项核验差值.csv存在时生成，计算完成尚无参考时不生成该目录。\n"
              "反力为连接施加在列名指定构件上的力，坐标为全局XY。节点弹性增量不含刚体运动。\n"
              "原始核查明细保留在上级目录。轨迹图需将同一对象的位置X和位置Y配对。\n";
        if(!guide)throw std::runtime_error("Origin说明写入失败");
    }
    // Only replace this generated folder. Never remove user/source results.
    auto old=dir/L"Origin制图_上一版";
    if(fs::exists(old))throw std::runtime_error("Origin上一版目录已存在");
    bool existed=fs::exists(dest);if(existed)fs::rename(dest,old);
    try {fs::rename(temp,dest);}catch(...){if(existed)fs::rename(old,dest);throw;}
    if(existed)fs::remove_all(old);
}
}
