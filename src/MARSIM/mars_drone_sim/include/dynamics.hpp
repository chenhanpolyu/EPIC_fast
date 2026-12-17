#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <stdio.h>

// using namespace std;
using namespace Eigen;

class dynamics
{
protected:
    Matrix3d Internal_mat;
    double mass;
    Vector4d q;
    Matrix3d R_body2world;
    Vector3d w_body, w_world;
    Vector3d acceleration;
    Vector3d velocity;
    Vector3d pos;
    Vector3d Force_world;
    Vector3d Force_body;
    Vector3d Torque_world;
    Vector3d Torque_body;

public:
    dynamics(double m, Eigen::Matrix3d I);
    ~dynamics();
    void initialize(Eigen::Vector3d p, Eigen::Vector4d quat);
    void step(double dt);

    Vector3d getPos();
    Vector3d getVel();
    Vector3d getAcc();
    Vector4d getQuat();
    Vector3d getAngularVel();
    Matrix3d getR();
};

dynamics::dynamics(double m, Eigen::Matrix3d I)
{
    mass = m;
    Internal_mat = I;
}

dynamics::~dynamics()
{
}

void dynamics::initialize(Eigen::Vector3d p, Eigen::Vector4d quat)
{
    pos = p;
    // Eigen::Quaterniond q_temp(quat(0), quat(1), quat(2), quat(3));
    // q = q_temp;
    // q.normalize();
    q << quat(0), quat(1), quat(2), quat(3);
    Eigen::Quaterniond quaternion(quat(0), quat(1), quat(2), quat(3));
    R_body2world = quaternion.matrix();
    w_body << 0,0,0;
    velocity << 0,0,0;
    acceleration << 0,0,0;
}

void dynamics::step(double dt)
{
    //from force to position
    acceleration = Force_world/mass;
    pos = pos + velocity*dt;
    velocity = velocity + acceleration*dt;

    //ouler equation
    w_body = w_body + dt * Internal_mat.inverse() * (Torque_body - w_body.cross(Internal_mat*w_body));

    //from angular velocity to quat (exact exponential map, always unit-norm)
    double w_norm = w_body.norm();
    Eigen::Quaterniond q_cur(q(0), q(1), q(2), q(3));
    Eigen::Quaterniond dq;
    if (w_norm > 1e-8) {
        double half_angle = 0.5 * w_norm * dt;
        double s = sin(half_angle) / w_norm;
        dq = Eigen::Quaterniond(cos(half_angle), w_body(0) * s, w_body(1) * s, w_body(2) * s);
    } else {
        dq = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);
    }
    Eigen::Quaterniond q_next = q_cur * dq;
    if (q_next.norm() > 1e-6 && std::isfinite(q_next.w())) {
        q_next.normalize();
        q << q_next.w(), q_next.x(), q_next.y(), q_next.z();
    } else {
        q << 1.0, 0.0, 0.0, 0.0;
    }
    R_body2world = Eigen::Quaterniond(q(0), q(1), q(2), q(3)).matrix();
}

Vector3d dynamics::getPos()
{
    return pos;
}

Vector3d dynamics::getVel()
{
    return velocity;
}

Vector3d dynamics::getAcc()
{
    return acceleration;
}

Vector4d dynamics::getQuat()
{
    // Vector4d q_temp;
    // q_temp << q.w(), q.x(), q.y(), q.z();
    return q;
}

Vector3d dynamics::getAngularVel()
{
    return w_body;
}

Matrix3d dynamics::getR()
{
    return R_body2world;
}