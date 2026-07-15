#pragma once

#include <QQuaternion>
#include <QString>
#include <QVector>
#include <QVector3D>

namespace NumericalIK {

struct JointParameters
{
    // 从上一个关节原点到当前关节原点的局部坐标偏移。
    QVector3D offset;

    // 当前关节坐标系的静态初始欧拉角，单位为度。
    QVector3D initialEulerDeg;

    // 当前关节的局部旋转轴。库内部会自动归一化。
    QVector3D rotationAxis{0.0f, 0.0f, 1.0f};

    double minimumDeg = -180.0;
    double maximumDeg = 180.0;

    // 加权阻尼最小二乘权重。越大越优先使用，0 表示禁用 IK 更新。
    double weight = 1.0;
};

struct RobotModel
{
    QVector<JointParameters> joints;

    // TCP 在最后一个关节局部坐标系中的偏移。
    QVector3D endEffectorOffset;
};

struct SolverOptions
{
    int maximumIterations = 160;
    double positionTolerance = 2.0;
    double derivativeStepRad = 1.0e-3;
    double damping = 8.0;
    double maximumStepRad = 0.12;
    double minimumStepRad = 1.0e-8;
    double linearSolvePivotEpsilon = 1.0e-12;
};

struct SolveRequest
{
    QVector<double> seedAnglesDeg;
    QVector3D targetPosition;
};

struct SolveResult
{
    bool success = false;
    QVector<double> jointAnglesDeg;
    QVector3D reachedPosition;
    QQuaternion reachedOrientation;
    double positionError = 0.0;
    int iterations = 0;
};

struct ForwardResult
{
    bool success = false;
    QVector3D position;
    QQuaternion orientation;
};

class Solver
{
public:
    explicit Solver(RobotModel model, SolverOptions options = {});

    bool isValid(QString *errorMessage = nullptr) const;
    int jointCount() const;

    const RobotModel &model() const;
    void setModel(RobotModel model);

    const SolverOptions &options() const;
    void setOptions(const SolverOptions &options);

    bool setJointLimit(int jointIndex, double minimumDeg, double maximumDeg);
    bool setJointWeight(int jointIndex, double weight);
    void setEndEffectorOffset(const QVector3D &offset);

    ForwardResult forward(const QVector<double> &jointAnglesDeg) const;
    SolveResult solve(const SolveRequest &request) const;

private:
    struct Pose
    {
        QVector3D position;
        QQuaternion orientation;
    };

    Pose calculatePose(const QVector<double> &jointAnglesDeg) const;
    QVector3D solveSymmetric3x3(const double matrix[3][3],
                                const QVector3D &rhs,
                                bool *ok) const;

    RobotModel m_model;
    SolverOptions m_options;
};

} // namespace NumericalIK
