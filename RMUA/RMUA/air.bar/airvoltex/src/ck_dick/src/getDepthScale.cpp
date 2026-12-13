#include<iostream>
#include "Circle.hpp"
using namespace std;
Scale getScale(RGBcircle receive){
    Scale res;
    res.x1 = receive.x-receive.r-deltad;
    res.x2 = receive.x+receive.r+deltad;
    res.y1 = receive.y-receive.r-deltad;
    res.y2 = receive.y+receive.r+deltad;
    if(res.x1<0){
        res.x1 = 0;
    }
    if(res.x2>640){
        res.x2 = 640;
    }
    if(res.y1<0){
        res.y1 = 0;
    }
    if(res.y2>480){
        res.y2 = 480;
    }
    return res;
}
