// Adapter to the same four C++ controllers as the pilot. Units: ENU metres, radians.
#include "model.hpp"
using namespace pilot;
struct Session{
    GP gp;
    Control control;
    vector<Point> path;
    double est=0;
    V last=V::Zero(),previous=V::Zero();
    Session(int mode,const char* fn):control(mode,gp){
        ifstream f(fn);
        Point r;
        while(f>>r.p.x()>>r.p.y()>>r.p.z()>>r.v.x()>>r.v.y()>>r.v.z()>>r.a.x()>>r.a.y()>>r.a.z())
            path.push_back(r);
    }
};
extern "C" void* init(int mode,const char* fn){
    auto s=new Session(mode,fn);
    if(s->path.empty()){delete s;return nullptr;}
    return s;
}
extern "C" void update(void* handle,int index,const double* state,double* cmd){
    Session& s=*static_cast<Session*>(handle);
    V p(state),v(state+3),z(state+6),acc(state+9);
    V q=convert(z*(g+s.est));
    V avg=force(.5*(q+s.previous));
    V u=s.control.run(s.path,index,p,v,q,acc,avg);
    s.previous=q;
    s.est=lag(q,u,pilot::decay).z();
    V f=force(u);
    for(int j=0;j<3;j++)cmd[j]=f[j];
}
