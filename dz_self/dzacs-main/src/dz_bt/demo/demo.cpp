#include <iostream>
#include "/home/duzhong/dzacs/src/dz_bt/include/dz_bt/ParamsServer.hpp"
#include <memory>
#include <unistd.h>
int main(){
    ParamsServer* params_server;
    params_server = ParamsServer::getInstance();
    int a = params_server->getParameter<int>("test",1);
    while(a!=999){
        std::cout<<a<<std::endl;
        a = params_server->getParameter<int>("test",1);
        sleep(1);
    }
    return 0;
}