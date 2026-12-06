#include "hivemorph/rbf_field.hpp"
#include <cmath>
#include <iostream>
using namespace hivemorph;
int main() {
    AnchorMatrix a{}, l{};
    a[0][0]=4.; a[0][1]=a[1][0]=2.; a[1][1]=3.;
    if (!cholesky(a,2,l) || std::abs(l[0][0]-2.)>1e-12 ||
        std::abs(l[1][0]-1.)>1e-12 || std::abs(l[1][1]-std::sqrt(2.))>1e-12) return 1;
    a[1][1]=0.; if (cholesky(a,2,l) || cholesky(a,49,l)) return 2;
    RbfField field(RbfConfig{});
    if (!field.add(0,{0,0,0},0,{20,20,20},1)) return 3;
    RbfPrediction out{};
    if (!field.predict(0,{0,0,0},0,out) || out.used || out.mean[0]!=0) return 4;
    if (!field.add(1,{0,0,0},0,{1,2,3},1) || !field.predict(0,{0,0,0},0,out) ||
        out.used!=1 || std::abs(out.mean[0]-1.)>.001) return 5;
    // A persistent node with many extreme own samples cannot validate itself,
    // even through the robust advection estimate or posterior variance.
    RbfConfig config{}; config.advection_scale_s=.8;
    RbfField with_self(config), peers_only(config);
    for (int i=0;i<12;++i) {
        const double t=i*.1;
        if (!with_self.add(0,{.1,0,0},t,{50,-40,30},1)) return 6;
        if (i%3==0) {
            Vec3d value{.5+i*.01,.2,-.1};
            if (!with_self.add(1,{.2,.1,0},t,value,.5) ||
                !peers_only.add(1,{.2,.1,0},t,value,.5)) return 7;
        }
    }
    RbfPrediction a1{}, a2{};
    if (!with_self.predict(0,{.3,0,0},1.2,a1) || !peers_only.predict(0,{.3,0,0},1.2,a2) ||
        a1.used!=4 || a2.used!=4) return 8;
    for (std::size_t axis=0;axis<3;++axis)
        if (std::abs(a1.mean[axis]-a2.mean[axis])>1e-12 ||
            std::abs(a1.variance[axis]-a2.variance[axis])>1e-12) return 9;
    RbfField masked(RbfConfig{});
    if (!masked.add(1,{0,0,0},0,{1,2,99},1) ||
        !masked.erase_owner_axis(1,2) ||
        !masked.add_masked(1,{0,0,0},1,{1,2,-99},1,{true,true,false}) ||
        !masked.predict(0,{0,0,0},1,out)) return 10;
    if (out.used_axis[0]!=2 || out.used_axis[1]!=2 || out.used_axis[2]!=0 ||
        std::abs(out.mean[0]-1.)>.01 || std::abs(out.mean[1]-2.)>.01 ||
        out.mean[2]!=0. || out.variance[2]!=1.) return 11;
    RbfAnchorView view{};
    if (!masked.anchor(0,view) || view.owner!=1 || view.valid_axis[2] || view.residual[2]!=0. ||
        view.residual[0]!=1. || masked.anchor(2,view)) return 12;
    std::cout << "RBF primitive checks passed\n";
}
