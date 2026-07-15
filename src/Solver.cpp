#include <NumericalIK/Solver.h>

#include <QtMath>

#include <algorithm>
#include <cmath>
#include <utility>

namespace NumericalIK {
namespace {

bool isFinite(const QVector3D &value)
{
    return std::isfinite(value.x())
        && std::isfinite(value.y())
        && std::isfinite(value.z());
}

} // namespace

Solver::Solver(RobotModel model, SolverOptions options)
    : m_model(std::move(model))
    , m_options(options)
{
}

bool Solver::isValid(QString *errorMessage) const
{
    const auto fail = [errorMessage](const QString &message) {
        if (errorMessage)
            *errorMessage = message;
        return false;
    };

    if (m_model.joints.isEmpty())
        return fail(QStringLiteral("机器人模型至少需要一个关节"));
    if (!isFinite(m_model.endEffectorOffset))
        return fail(QStringLiteral("TCP 偏移包含非有限数值"));

    for (int index = 0; index < m_model.joints.size(); ++index) {
        const JointParameters &joint = m_model.joints[index];
        if (!isFinite(joint.offset) || !isFinite(joint.initialEulerDeg)
            || !isFinite(joint.rotationAxis)) {
            return fail(QStringLiteral("关节 J%1 的坐标参数无效").arg(index + 1));
        }
        if (joint.rotationAxis.lengthSquared() < 1.0e-12f)
            return fail(QStringLiteral("关节 J%1 的旋转轴长度为零").arg(index + 1));
        if (!std::isfinite(joint.minimumDeg) || !std::isfinite(joint.maximumDeg)
            || joint.minimumDeg >= joint.maximumDeg) {
            return fail(QStringLiteral("关节 J%1 的限位无效").arg(index + 1));
        }
        if (!std::isfinite(joint.weight) || joint.weight < 0.0)
            return fail(QStringLiteral("关节 J%1 的权重无效").arg(index + 1));
    }

    if (m_options.maximumIterations <= 0
        || !std::isfinite(m_options.positionTolerance)
        || m_options.positionTolerance <= 0.0
        || !std::isfinite(m_options.derivativeStepRad)
        || m_options.derivativeStepRad <= 0.0
        || !std::isfinite(m_options.damping)
        || m_options.damping < 0.0
        || !std::isfinite(m_options.maximumStepRad)
        || m_options.maximumStepRad <= 0.0
        || !std::isfinite(m_options.minimumStepRad)
        || m_options.minimumStepRad < 0.0
        || !std::isfinite(m_options.linearSolvePivotEpsilon)
        || m_options.linearSolvePivotEpsilon <= 0.0) {
        return fail(QStringLiteral("数值求解参数无效"));
    }

    if (errorMessage)
        errorMessage->clear();
    return true;
}

int Solver::jointCount() const
{
    return m_model.joints.size();
}

const RobotModel &Solver::model() const
{
    return m_model;
}

void Solver::setModel(RobotModel model)
{
    m_model = std::move(model);
}

const SolverOptions &Solver::options() const
{
    return m_options;
}

void Solver::setOptions(const SolverOptions &options)
{
    m_options = options;
}

bool Solver::setJointLimit(int jointIndex, double minimumDeg, double maximumDeg)
{
    if (jointIndex < 0 || jointIndex >= m_model.joints.size()
        || !std::isfinite(minimumDeg) || !std::isfinite(maximumDeg)
        || minimumDeg >= maximumDeg) {
        return false;
    }

    m_model.joints[jointIndex].minimumDeg = minimumDeg;
    m_model.joints[jointIndex].maximumDeg = maximumDeg;
    return true;
}

bool Solver::setJointWeight(int jointIndex, double weight)
{
    if (jointIndex < 0 || jointIndex >= m_model.joints.size()
        || !std::isfinite(weight) || weight < 0.0) {
        return false;
    }

    m_model.joints[jointIndex].weight = weight;
    return true;
}

void Solver::setEndEffectorOffset(const QVector3D &offset)
{
    m_model.endEffectorOffset = offset;
}

Solver::Pose Solver::calculatePose(const QVector<double> &jointAnglesDeg) const
{
    Pose pose{{0.0f, 0.0f, 0.0f}, QQuaternion()};

    for (int index = 0; index < m_model.joints.size(); ++index) {
        const JointParameters &joint = m_model.joints[index];
        pose.position += pose.orientation.rotatedVector(joint.offset);

        const double angleDeg = index < jointAnglesDeg.size()
                              ? jointAnglesDeg[index]
                              : 0.0;
        const QQuaternion initialRotation =
            QQuaternion::fromEulerAngles(joint.initialEulerDeg);
        const QQuaternion jointRotation = QQuaternion::fromAxisAndAngle(
            joint.rotationAxis.normalized(), float(angleDeg));

        pose.orientation *= initialRotation * jointRotation;
        pose.orientation.normalize();
    }

    pose.position += pose.orientation.rotatedVector(m_model.endEffectorOffset);
    return pose;
}

ForwardResult Solver::forward(const QVector<double> &jointAnglesDeg) const
{
    ForwardResult result;
    if (!isValid() || jointAnglesDeg.size() != m_model.joints.size())
        return result;

    const Pose pose = calculatePose(jointAnglesDeg);
    result.success = true;
    result.position = pose.position;
    result.orientation = pose.orientation;
    return result;
}

QVector3D Solver::solveSymmetric3x3(const double matrix[3][3],
                                    const QVector3D &rhs,
                                    bool *ok) const
{
    double augmented[3][4] = {
        {matrix[0][0], matrix[0][1], matrix[0][2], rhs.x()},
        {matrix[1][0], matrix[1][1], matrix[1][2], rhs.y()},
        {matrix[2][0], matrix[2][1], matrix[2][2], rhs.z()},
    };

    for (int column = 0; column < 3; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 3; ++row) {
            if (std::abs(augmented[row][column]) > std::abs(augmented[pivot][column]))
                pivot = row;
        }

        if (std::abs(augmented[pivot][column]) < m_options.linearSolvePivotEpsilon) {
            *ok = false;
            return {};
        }

        if (pivot != column) {
            for (int entry = column; entry < 4; ++entry)
                std::swap(augmented[column][entry], augmented[pivot][entry]);
        }

        const double divisor = augmented[column][column];
        for (int entry = column; entry < 4; ++entry)
            augmented[column][entry] /= divisor;

        for (int row = 0; row < 3; ++row) {
            if (row == column)
                continue;
            const double factor = augmented[row][column];
            for (int entry = column; entry < 4; ++entry)
                augmented[row][entry] -= factor * augmented[column][entry];
        }
    }

    *ok = true;
    return {float(augmented[0][3]), float(augmented[1][3]), float(augmented[2][3])};
}

SolveResult Solver::solve(const SolveRequest &request) const
{
    SolveResult result;
    if (!isValid() || !isFinite(request.targetPosition))
        return result;

    QVector<double> angles = request.seedAnglesDeg;
    angles.resize(m_model.joints.size());
    for (int index = 0; index < angles.size(); ++index) {
        if (!std::isfinite(angles[index]))
            angles[index] = 0.0;
        angles[index] = std::clamp(angles[index],
                                   m_model.joints[index].minimumDeg,
                                   m_model.joints[index].maximumDeg);
    }

    QVector<double> bestAngles = angles;
    Pose bestPose = calculatePose(angles);
    double bestError = (request.targetPosition - bestPose.position).length();

    for (int iteration = 0; iteration < m_options.maximumIterations; ++iteration) {
        const Pose currentPose = calculatePose(angles);
        const QVector3D error = request.targetPosition - currentPose.position;
        const double currentError = error.length();
        result.iterations = iteration + 1;

        if (currentError < bestError) {
            bestError = currentError;
            bestAngles = angles;
            bestPose = currentPose;
        }

        if (currentError <= m_options.positionTolerance) {
            result.success = true;
            break;
        }

        QVector<QVector3D> jacobian(m_model.joints.size());
        for (int jointIndex = 0; jointIndex < m_model.joints.size(); ++jointIndex) {
            QVector<double> perturbed = angles;
            perturbed[jointIndex] += qRadiansToDegrees(m_options.derivativeStepRad);
            jacobian[jointIndex] =
                (calculatePose(perturbed).position - currentPose.position)
                / m_options.derivativeStepRad;
        }

        double normal[3][3] = {};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                for (int jointIndex = 0; jointIndex < m_model.joints.size(); ++jointIndex) {
                    const double weight = std::max(0.0, m_model.joints[jointIndex].weight);
                    normal[row][column] += weight
                                             * jacobian[jointIndex][row]
                                             * jacobian[jointIndex][column];
                }
            }
            normal[row][row] += m_options.damping * m_options.damping;
        }

        bool invertible = false;
        const QVector3D intermediate = solveSymmetric3x3(normal, error, &invertible);
        if (!invertible)
            break;

        double maximumAppliedStep = 0.0;
        for (int jointIndex = 0; jointIndex < m_model.joints.size(); ++jointIndex) {
            const double weight = std::max(0.0, m_model.joints[jointIndex].weight);
            double deltaRad = weight * QVector3D::dotProduct(jacobian[jointIndex], intermediate);
            deltaRad = std::clamp(deltaRad,
                                  -m_options.maximumStepRad,
                                  m_options.maximumStepRad);
            maximumAppliedStep = std::max(maximumAppliedStep, std::abs(deltaRad));
            angles[jointIndex] = std::clamp(
                angles[jointIndex] + qRadiansToDegrees(deltaRad),
                m_model.joints[jointIndex].minimumDeg,
                m_model.joints[jointIndex].maximumDeg);
        }

        if (maximumAppliedStep < m_options.minimumStepRad)
            break;
    }

    const Pose finalPose = calculatePose(angles);
    const double finalError = (request.targetPosition - finalPose.position).length();
    if (finalError < bestError) {
        bestError = finalError;
        bestAngles = angles;
        bestPose = finalPose;
    }

    result.jointAnglesDeg = bestAngles;
    result.reachedPosition = bestPose.position;
    result.reachedOrientation = bestPose.orientation;
    result.positionError = bestError;
    result.success = result.success || bestError <= m_options.positionTolerance;
    return result;
}

} // namespace NumericalIK
