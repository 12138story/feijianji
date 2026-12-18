#pragma once
#include "FourBarInput.h"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace mech {
namespace motion_detail {
struct Jet { double v=0,d=0,dd=0; };
inline Jet add(Jet a,Jet b) {return {a.v+b.v,a.d+b.d,a.dd+b.dd};}
inline Jet scale(Jet a,double k) {return {k*a.v,k*a.d,k*a.dd};}
inline Jet mul(Jet a,Jet b) {return {a.v*b.v,a.d*b.v+a.v*b.d,a.dd*b.v+2*a.d*b.d+a.v*b.dd};}
inline Jet inverse(Jet a) {
    if(a.v==0) throw std::invalid_argument("驱动函数除零");
    return {1/a.v,-a.d/(a.v*a.v),2*a.d*a.d/(a.v*a.v*a.v)-a.dd/(a.v*a.v)};
}
// 独立解析函数并同时计算一、二阶导数；输入区无需另填导数。
// 支持 time、PI、数值的 d 后缀、+ - * /、括号、整数幂 ** 或 ^、SIN/COS。
class Parser {
    const std::string& text; size_t at=0; double time;
    void space(){while(at<text.size() && std::isspace(static_cast<unsigned char>(text[at])))++at;}
    bool take(char c){space();if(at<text.size() && text[at]==c){++at;return true;}return false;}
    [[noreturn]] void fail(){throw std::invalid_argument("不支持或不完整的驱动表达式："+text);}
    Jet expression(){
        auto a=term();
        for(;;){if(take('+'))a=add(a,term());else if(take('-'))a=add(a,scale(term(),-1));else return a;}
    }
    Jet term(){
        auto a=unary();
        for(;;){
            space();
            if(at<text.size() && text[at]=='*' && (at+1==text.size() || text[at+1]!='*')){++at;a=mul(a,unary());}
            else if(take('/'))a=mul(a,inverse(unary()));else return a;
        }
    }
    Jet unary(){if(take('+'))return unary();if(take('-'))return scale(unary(),-1);return power();}
    Jet power(){
        auto a=atom(); space();
        bool exponent=take('^');
        if(!exponent && at+1<text.size() && text[at]=='*' && text[at+1]=='*'){at+=2;exponent=true;}
        if(exponent){
            const auto b=unary();
            if(b.d!=0 || b.dd!=0 || !std::isfinite(b.v) || b.v!=std::floor(b.v) || std::abs(b.v)>32)fail();
            const int n=static_cast<int>(b.v); Jet result{1,0,0};
            for(int i=0;i<std::abs(n);++i)result=mul(result,a);
            a=n<0?inverse(result):result;
        }
        return a;
    }
    Jet atom(){
        space();
        if(take('(')){auto a=expression();if(!take(')'))fail();return a;}
        if(at>=text.size())fail();
        if(std::isdigit(static_cast<unsigned char>(text[at])) || text[at]=='.'){
            char* end=nullptr;const char* begin=text.c_str()+at;double v=std::strtod(begin,&end);
            if(end==begin)fail();at=static_cast<size_t>(end-text.c_str());
            if(at<text.size() && (text[at]=='d' || text[at]=='D')){++at;v*=std::acos(-1.0)/180;}
            return {v,0,0};
        }
        std::string name;
        while(at<text.size() && std::isalpha(static_cast<unsigned char>(text[at])))
            name+=static_cast<char>(std::toupper(static_cast<unsigned char>(text[at++])));
        if(name=="TIME")return {time,1,0};
        if(name=="PI")return {std::acos(-1.0),0,0};
        if(name=="SIN" || name=="COS"){
            if(!take('('))fail();const auto a=expression();if(!take(')'))fail();
            const double s=std::sin(a.v),c=std::cos(a.v);
            if(name=="SIN")return {s,c*a.d,c*a.dd-s*a.d*a.d};
            return {c,-s*a.d,-s*a.dd-c*a.d*a.d};
        }
        fail();
    }
public:
    Parser(const std::string& s,double t):text(s),time(t){}
    Jet run(){const auto a=expression();space();if(at!=text.size())fail();
        if(!std::isfinite(a.v)||!std::isfinite(a.d)||!std::isfinite(a.dd))fail();return a;}
};
} // namespace motion_detail
inline DriveMotion evaluateAdamsMotion(const std::string& expression,double time){
    const auto value=motion_detail::Parser(expression,time).run();
    const double deg=180/std::acos(-1.0);
    return {value.v*deg,value.d*deg,value.dd*deg};
}
} // namespace mech
