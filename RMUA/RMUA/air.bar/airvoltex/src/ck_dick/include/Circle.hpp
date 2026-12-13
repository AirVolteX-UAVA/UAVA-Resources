struct RGBcircle{
    //圆心
    int x;
    int y;
    //半径
    int r;
};
struct Scale{
    int x1;
    int x2;
    int y1;
    int y2;
};
struct cameraInWorld{
    float x;
    float y;
    float z;
    float x1;
    float y1;
    float z1;
    float w1;
};
struct cameraXYZ{
    float x;
    float y;
    float z;




};

struct ansPosition{
    float x;
    float y;
    float z;
};
Scale getScale(RGBcircle receive);
//内外环向外距离 20px
const int deltad = 20;