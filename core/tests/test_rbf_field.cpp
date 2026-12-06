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
    std::cout << "RBF primitive checks passed\n";
}
