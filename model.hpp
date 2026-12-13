#pragma once
#include <Eigen/Dense>
#include <vector>
#include <array>
#include <fstream>
#include <iostream>
#include <random>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <string>
#include <stdexcept>

namespace pilot {
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using X=Eigen::Matrix<double,9,1>;
using A=Eigen::Matrix<double,9,9>;
using B=Eigen::Matrix<double,9,3>;
using K=Eigen::Matrix<double,3,9>;
using namespace std;
constexpr double h=.02, g=9.81, m0=2.;
const V G(0,0,g),linear(.17,.17,.19),tau(.085,.085,.055);
struct Point{ V p,v,a; };
struct GP {
    array<V,1201> lut;
    GP(){
        ifstream file("out/gp.txt");
        for(auto& y:lut) if(!(file>>y.x()>>y.y()>>y.z())) throw runtime_error("GP file");
    }
    V eval(V v,V& jac) const{
        V y;
        for(int j=0;j<3;j++){
            double q=clamp((v[j]+6.)*100.,0.,1200.);
            int i=min(int(q),1199);
            double dy=lut[i+1][j]-lut[i][j];
            y[j]=lut[i][j]+(q-i)*dy;
            jac[j]=abs(v[j])<6?dy*100.:0;
        }
        return y;
    }
};
// u=[g*pitch, -g*roll, T/m0-g], yaw=0, z up. Virtual input units m/s^2.
V limit(V u){
    double ratio=u.head<2>().norm()/(g*.55);
    if(ratio>1.)u.head<2>()/=ratio;
    u.z()=clamp(u.z(),-.70*g,.70*g);
    return u;
}
V convert(V f){
    return limit(V(g*atan2(f.x(),f.z()),g*atan2(f.y(),hypot(f.x(),f.z())),f.norm()-g));
}
V force(V q,M* J=nullptr){
    double a=q.x()/g,b=q.y()/g,T=g+q.z(),sa=sin(a),ca=cos(a),sb=sin(b),cb=cos(b);
    V z(sa*cb,sb,ca*cb);
    if(J){
        J->col(0)=T/g*V(ca*cb,0.,-sa*cb);
        J->col(1)=T/g*V(-sa*sb,cb,-ca*sb);
        J->col(2)=z;
    }
    return T*z;
}
V retention(double dt,V tc){return (-dt*tc.array().inverse()).exp().matrix();}
const V decay=retention(h,tau);
const V halfDecay=retention(h/2,tau);
V lag(V start,V u,V alpha){return u+alpha.cwiseProduct(start-u);}
X step(const X& x,V u,const GP* gp,A* fx=nullptr,B* fu=nullptr){
    V p=x.head<3>(),v=x.segment<3>(3),q=x.tail<3>();
    M J;
    V a=force(lag(q,u,halfDecay),fx?&J:nullptr)-G-linear.cwiseProduct(v);
    V slope=V::Zero();
    if(gp)a+=gp->eval(v,slope);
    if(fx){
        M da=(slope-linear).asDiagonal(),dq=J*halfDecay.asDiagonal(),du=J*(V::Ones()-halfDecay).asDiagonal();
        fx->setIdentity();fu->setZero();
        fx->block<3,3>(0,3)=h*M::Identity()+.5*h*h*da;
        fx->block<3,3>(3,3)+=h*da;
        fx->block<3,3>(0,6)=.5*h*h*dq;
        fx->block<3,3>(3,6)=h*dq;
        fx->block<3,3>(6,6)=decay.asDiagonal();
        fu->topRows<3>()=.5*h*h*du;
        fu->middleRows<3>(3)=h*du;
        fu->bottomRows<3>()=(V::Ones()-decay).asDiagonal();
    }
    X y;
    y<<p+h*v+.5*h*h*a,v+h*a,lag(q,u,decay);
    return y;
}

// Warm-started iLQR with projected commands, finite line search and two passes.
struct NMPC {
    static constexpr int N=30;
    using Inputs=array<V,N>;
    using States=array<X,N+1>;
    Inputs u,d;
    States target,x;
    array<K,N> gain;
    A Q;
    M R=.085*M::Identity();
    const GP* gp;
    NMPC(const GP* model):gp(model){
        X cost;cost<<95,95,120,10,10,13,.03,.03,.03;
        Q=cost.asDiagonal();
        u.fill(V::Zero());
    }
    double rollout(const States& states,const Inputs& controls)const{
        double s=0;
        for(int i=0;i<=N;i++){
            X e=states[i]-target[i];
            s+=(i==N?8.:1.)*e.dot(Q*e);
            if(i<N){
                V du=controls[i]-target[i].tail<3>();
                s+=du.dot(R*du);
            }
        }
        return s;
    }
    V run(X state,const vector<Point>& ref,int idx){
        for(int k=0;k<=N;k++){
            const auto& p=ref[min(int(ref.size())-1,idx+k)];
            // Identical reference and input regularizer for both predictors.
            target[k]<<p.p,p.v,convert(G+p.a+linear.cwiseProduct(p.v));
        }
        for(int k=1;k<N;k++)u[k-1]=u[k];
        u[N-1]=target[N].tail<3>();
        x[0]=state;
        for(int k=0;k<N;k++)x[k+1]=step(x[k],u[k],gp);
        double cost=rollout(x,u);
        for(int iter=0;iter<2;iter++){
            A P=8.*Q;
            X b=P*(x[N]-target[N]);
            for(int k=N-1;k>=0;k--){
                A F; B D;
                step(x[k],u[k],gp,&F,&D);
                M S=R+D.transpose()*P*D;
                K U=D.transpose()*P*F;
                V l=R*(u[k]-target[k].tail<3>())+D.transpose()*b;
                Eigen::LDLT<M> ldlt(S);
                if(!ldlt.isPositive())throw runtime_error("indefinite backward pass");
                d[k]=-ldlt.solve(l);
                gain[k]=-ldlt.solve(U);
                X nb=Q*(x[k]-target[k])+F.transpose()*b+U.transpose()*d[k];
                A nP=Q+F.transpose()*P*F+U.transpose()*gain[k];
                P=.5*(nP+nP.transpose());
                b=nb;
            }
            bool improved=false;
            for(double alpha:{1.,.5,.25,.125}){
                States y; Inputs trial;
                y[0]=state;
                for(int k=0;k<N;k++){
                    trial[k]=limit(u[k]+alpha*d[k]+gain[k]*(y[k]-x[k]));
                    y[k+1]=step(y[k],trial[k],gp);
                }
                double val=rollout(y,trial);
                if(val<cost){cost=val;u=trial;x=y;improved=true;break;}
            }
            if(!improved)break;
        }
        return u[0];
    }
};

struct Control {
    int mode;
    NMPC solver;
    V integ=V::Zero(),bias=V::Zero(),prev=V::Zero();
    Control(int mode,const GP& gp):mode(mode),solver(mode==3?&gp:nullptr){}
    V run(const vector<Point>& path,int i,V p,V v,V q,V imu,V nominalApplied){
        const auto& r=path.at(i);
        V ep=r.p-p,ev=r.v-v;
        V desired=r.a+V(6.5,6.5,8.).cwiseProduct(ep)+V(4.2,4.2,4.8).cwiseProduct(ev);
        V u;
        if(mode==0){
            // Position PID, derivative obtained from velocity error.
            V candidate=(integ+h*ep).cwiseMax(-.9).cwiseMin(.9);
            V f=G+desired+linear.cwiseProduct(v)+V(2.6,2.6,4.5).cwiseProduct(candidate);
            u=convert(f);
            if((force(u)-f).norm()<1e-6)integ=candidate;
        }else if(mode==2){
            // Matched filter on measured acceleration and estimated previous thrust vector.
            if(i)bias+=(1-exp(-h*14.))*(nominalApplied-G-imu-bias);
            u=convert(G+desired+bias.cwiseMax(-4.).cwiseMin(4.));
        }else{
            X x;x<<p,v,q;
            u=solver.run(x,path,i);
        }
        return prev=u;
    }
};
}
