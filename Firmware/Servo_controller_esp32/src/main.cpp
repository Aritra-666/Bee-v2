#include<Arduino.h>
#include<cmath.h>
#include <Adafruit_PWMServoDriver.h>



#define SERVOMIN 120
#define SERVOMAX 600
#define PI 3.14159265358979323846
#define O_LENGTH 50.2
#define MOD_H 28
#define MOD_F 56
#define MOD_K 80


Adafruit_PWMServoDriver pwm;

class Servo{

    public:
        uint8_t channel;
        float offset;
        bool inverted;

        Servo(uint8_t ch, float off , bool inv):channel(ch),offset(off),inverted(inv){}

        void write(float angle){
            if(this->inverted)angle = 180 - angle;
            angle = constrain(angle + this->offset, 20.0f, 160.0f);
            int pulse = map(angle, 20.0f , 160.0f, SERVOMIN, SERVOMAX);
            pwm.setPWM(this->channel, 0, pulse);
        }

};


class Vector {
public:
    double x, y, z;

    Vector() : x(0), y(0), z(0) {}
    Vector(double x, double y, double z) : x(x), y(y), z(z) {}

    Vector operator+(const Vector& v) const {
        return Vector(x + v.x, y + v.y, z + v.z);
    }

    Vector operator-(const Vector& v) const {
        return Vector(x - v.x, y - v.y, z - v.z);
    }

    Vector operator*(double s) const {
        return Vector(x * s, y * s, z * s);
    }

    Vector operator/(double s) const {
        return Vector(x / s, y / s, z / s);
    }

    double dot(const Vector& v) const {
        return x * v.x + y * v.y + z * v.z;
    }

    Vector cross(const Vector& v) const {
        return Vector(
            y * v.z - z * v.y,
            z * v.x - x * v.z,
            x * v.y - y * v.x
        );
    }

    double magnitude() const {
        return sqrt(x * x + y * y + z * z);
    }

    double distanceTo(const Vector& v) const {
        return (*this - v).magnitude();
    }

    double angleTo(const Vector& v) const {
        double denominator = magnitude() * v.magnitude();
        if (denominator == 0) return 0;

        double value = dot(v) / denominator;
        value = constrain(value, -1.0, 1.0);

        return acos(value) * 180.0 / PI;
    }

    double xyAngle() const {
        return atan2(y, x) * 180.0 / PI;
    }

};



class Matrix3 {
public:

    double m[3][3];

    Matrix3() {
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                m[i][j] = 0;
    }

    static Matrix3 identity() {

        Matrix3 result;

        result.m[0][0] = 1;
        result.m[1][1] = 1;
        result.m[2][2] = 1;

        return result;
    }

    Vector operator*(const Vector& v) const {

        return Vector(
            m[0][0] * v.x +
            m[0][1] * v.y +
            m[0][2] * v.z,

            m[1][0] * v.x +
            m[1][1] * v.y +
            m[1][2] * v.z,

            m[2][0] * v.x +
            m[2][1] * v.y +
            m[2][2] * v.z
        );
    }

    Matrix3 operator*(const Matrix3& other) const {

        Matrix3 result;

        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    result.m[i][j] +=
                    m[i][k] * other.m[k][j];
                }
            }
        }

        return result;
    }

    static Matrix3 rotationX(double angle) {

        double a = angle * PI / 180.0;

        double c = cos(a);
        double s = sin(a);

        Matrix3 R = identity();

        R.m[1][1] = c;
        R.m[1][2] = -s;

        R.m[2][1] = s;
        R.m[2][2] = c;

        return R;
    }

    static Matrix3 rotationY(double angle) {

        double a = angle * PI / 180.0;

        double c = cos(a);
        double s = sin(a);

        Matrix3 R = identity();

        R.m[0][0] = c;
        R.m[0][2] = s;

        R.m[2][0] = -s;
        R.m[2][2] = c;

        return R;
    }

    static Matrix3 rotationZ(double angle) {

        double a = angle * PI / 180.0;

        double c = cos(a);
        double s = sin(a);

        Matrix3 R = identity();

        R.m[0][0] = c;
        R.m[0][1] = -s;

        R.m[1][0] = s;
        R.m[1][1] = c;

        return R;
    }
};


Servo servo_list[] = {

    Servo(0,  -3, false),
    Servo(1,   9, true),
    Servo(2,  15, false),

    Servo(3,  -8, true),
    Servo(4,  -2, false),
    Servo(5, -15, true),

    Servo(6,  -3, false),
    Servo(7,   2, true),
    Servo(8,  10, false),

    Servo(9,   5, true),
    Servo(10, 14, false),
    Servo(11, -5, true)

};


void setup(){

    Serial.begin(115200);

    Wire.begin(21, 22);

    pwm.begin();
    pwm.setPWMFreq(50);


}

void loop(){

}
