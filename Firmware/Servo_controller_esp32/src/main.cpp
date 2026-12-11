#include<Arduino.h>
#include<cmath>
#include<Wire.h>
#include <Adafruit_PWMServoDriver.h>



#define SERVOMIN 120
#define SERVOMAX 600
#define PI 3.14159265358979323846
#define ANGLE_STEP 5
#define HIP_COR 35.5
#define O_LENGTH 50.2
#define MOD_H 28
#define MOD_F 56
#define MOD_K 80


Adafruit_PWMServoDriver pwm;


class Servo {
public:
    uint8_t channel;
    float offset;
    bool inverted;
    float currentAngle;

    Servo(uint8_t ch, float off, bool inv): channel(ch), offset(off), inverted(inv),
    currentAngle(90.0f) {}

    void write(float angle) {
        float outputAngle = angle;

        if (inverted)
            outputAngle = 180.0f - outputAngle;

        outputAngle = constrain(
            outputAngle + offset, 20.0f, 160.0f
        );

        int pulse = SERVOMIN +
        (outputAngle - 20.0f) *
        (SERVOMAX - SERVOMIN) / 140.0f;

        pwm.setPWM(channel, 0, pulse);
    }

    void moveTo(double targetAngle ) {
        float stepSize = (targetAngle - currentAngle) / ANGLE_STEP;

        for (int i = 0; i < ANGLE_STEP; i++) {
            currentAngle += stepSize;
            write(currentAngle);
            delay(20);
        }

        currentAngle = targetAngle;
        write(currentAngle);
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

        double magnitudeSquared() const {
            return x*x + y*y + z*z;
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


        Vector xyPlain()const{
            return Vector(x,y,0);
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

class State {
    public:
        Vector FL;
        Vector FR;
        Vector RL;
        Vector RR;

        State(Vector fl, Vector fr, Vector rl, Vector rr)
        : FL(fl), FR(fr), RL(rl), RR(rr) {}

        void rotate(const Matrix3& matrix) {
            FL = matrix * FL;
            FR = matrix * FR;
            RL = matrix * RL;
            RR = matrix * RR;
        }

        Vector& operator[](int i) {
            switch (i) {
                case 0: return FL;
                case 1: return FR;
                case 2: return RL;
                case 3: return RR;
            }
            return FL;
        }

        const Vector& operator[](int i) const {
            switch (i) {
                case 0: return FL;
                case 1: return FR;
                case 2: return RL;
                case 3: return RR;
            }
            return FL;
        }
};

struct JointAngles {
    double H;
    double F;
    double K;
};

Servo servo_list[] = {

    Servo(0,  -3, false),
    Servo(1,   9, true),
    Servo(2,  12, false),

    Servo(3,  -4, true),
    Servo(4,   3, false),
    Servo(5,  -2, true),

    Servo(6,  -3, false),
    Servo(7,   10, true),
    Servo(8,  7, false),

    Servo(9,   0, true),
    Servo(10,  7, false),
    Servo(11,  2, true)

};

JointAngles IK(const Vector& R , uint8_t leg){
            Vector A;
            switch (leg) {
                case 0: A = Vector(HIP_COR, HIP_COR, 0); break;
                case 1: A = Vector(HIP_COR, -HIP_COR, 0); break;
                case 2: A = Vector(-HIP_COR, HIP_COR, 0); break;
                case 3: A = Vector(-HIP_COR, -HIP_COR, 0); break;
                default: return {90,90,90};
            }

            Vector D = R.xyPlain() - A;

            double H_angle = atan2(D.y, D.x) * 180.0 / PI;

            double C = 28.0 / D.magnitude();
            Vector H = D*C;
            Vector P = (R - A) - H;

            double K_angle = 180.0 -
            acos(
                (MOD_F * MOD_F + MOD_K * MOD_K - P.magnitudeSquared()) /
                (2.0 * MOD_F * MOD_K)
            ) * 180.0 / PI;

            double psi = acos(
                constrain(
                    (MOD_F * MOD_F + P.magnitudeSquared() - MOD_K*MOD_K) /
                    (2.0 * MOD_F * P.magnitude()),
                          -1.0, 1.0
                )
            ) * 180.0 / PI;


            double P_horiz = sqrt(P.x*P.x + P.y*P.y);
            double Pzy = atan2(P_horiz, P.z)*180.0 /PI;
            double F_angle = Pzy - psi;

            Serial.printf("%.2f  +  %.2f",Pzy,psi);


            return {abs(H_angle),F_angle,K_angle};
}

int MoveToState(const State& S) {
    JointAngles L[4];
    for (int i = 0; i < 4; i++) {
         L[i] = IK(S[i], i);

        Serial.printf("%d : %.2f %.2f %.2f\n",i ,L[i].H , L[i].F ,L[i].K);

    }

    for(int i = 0 ; i<2 ; i++){
        servo_list[i * 3].moveTo(L[i].H);
        servo_list[(3-i) * 3].moveTo(L[3-i].H);
        delay(20);
        servo_list[i * 3 + 1].moveTo(L[i].F);
        servo_list[(3-i)  * 3 + 1].moveTo(L[3-i].F);
        delay(20);
        servo_list[i * 3 + 2].moveTo(L[i].K);
        servo_list[(3-i)  * 3 + 2].moveTo(L[3-i].K);
        delay(20);
    }

    return 0;
}


void setup(){

        Serial.begin(115200);

        Wire.begin(21, 22);

        pwm.begin();
        pwm.setPWMFreq(50);

        for(int i = 0; i<12 ; i++)servo_list[i].write(90);

        delay(3000);

        MoveToState(State(
            Vector (100,100,-80),
            Vector (100,-100,-80),
            Vector (-100,100,-80),
            Vector (-100,-100,-80)

        ));

        delay(3000);

        MoveToState(State(
        Vector (100,100,-60),
        Vector (100,-100,-60),
        Vector (-100,100,-60),
        Vector (-100,-100,-60)

        ));


}


void loop(){

}
