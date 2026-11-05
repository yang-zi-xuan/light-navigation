#include "control.hpp"
#include <iostream>

int main() {
    try {
        const int r1=1,l1=2,r2=16,l2=32,b=512,x=1024,y=2048,up=4096;
        const std::vector<std::pair<int,int>> ordinary{{r1,0},{x,1},{y,2},{b,3}};
        const std::vector<std::pair<int,int>> fsq{{l1|x,0},{l1|up,1}};
        auto request=[&](int keys,int previous) {
            bool stop=keys&(l2|r2);
            int scripted=policyRequest(keys,previous,fsq,stop);
            int normal=policyRequest(keys,previous,ordinary,stop||buttonHeld(keys,fsq));
            return std::pair<int,int>{scripted,normal};
        };
        require(request(l1,0)==std::make_pair(-1,-1),"L1 alone must not switch");
        require(request(l1|x,l1)==std::make_pair(0,-1),"L1 then X must recover, not select LSIO");
        require(request(l1|up,l1)==std::make_pair(1,-1),"L1 then up must select stand2lie");
        require(request(l1|x,l1|x)==std::make_pair(-1,-1),"Held chord must not restart");
        require(request(x,l1|x)==std::make_pair(-1,-1),"Releasing L1 must not select LSIO");
        require(request(x,0)==std::make_pair(-1,1),"Fresh X must return to LSIO");
        require(request(l1|x|up,l1)==std::make_pair(0,-1),"Recovery must take precedence");
        for(int stop:{l2,r2})for(int keys:{l1|x,l1|up,r1,x,y,b})
            require(request(keys|stop,0)==std::make_pair(-1,-1),"E-stop must block all switches");
        for(auto entry:ordinary)
            require(request(entry.first,0)==std::make_pair(-1,entry.second),"Existing key changed");
        require(request(l1|x,0)==std::make_pair(0,-1),"Re-entry chord must restart recovery");
        std::cout<<"PASS: FSQ chord priority, edge/release/re-entry behavior, existing buttons and e-stop\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
