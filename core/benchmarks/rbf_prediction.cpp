#include "hivemorph/rbf_field.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>
int main(){hivemorph::RbfField f({}); for(int i=0;i<48;++i) f.add(i%8,{i*.02,std::sin(i*.1),1},i*.02,{std::sin(i),std::cos(i),.1},1); std::vector<double> us; us.reserve(4000); double sum=0; for(int i=0;i<4100;++i){hivemorph::RbfPrediction p{}; auto a=std::chrono::steady_clock::now(); bool ok=f.predict(31,{.1,.2,1},1.1,p); auto b=std::chrono::steady_clock::now(); if(!ok)return 1;sum+=p.mean[0];if(i>=100)us.push_back(std::chrono::duration<double,std::micro>(b-a).count());} double mean=0;for(auto t:us)mean+=t;std::sort(us.begin(),us.end()); std::printf("RBF prediction n=48, 4000 samples, mean %.2f us p99 %.2f us, checksum %.4f\n",mean/us.size(),us[static_cast<int>(us.size()*.99)-1],sum);}
