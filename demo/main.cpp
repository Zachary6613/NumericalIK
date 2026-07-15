#include <NumericalIK/Solver.h>

#include <QCoreApplication>
#include <QDebug>

namespace {

NumericalIK::RobotModel createArmCtrlModel()
{
    using NumericalIK::JointParameters;

    NumericalIK::RobotModel model;
    model.joints = {
        JointParameters{{0.459f, 78.048f, 0.56895f},      {}, {0.0f, 1.0f, 0.0f}, -170.0, 170.0, 1.0},
        JointParameters{{13.287f, 66.219f, -50.49358f},   {}, {0.0f, 0.0f, 1.0f},   -9.0, 160.0, 1.0},
        JointParameters{{241.924f, 15.241f, 46.4403f},    {}, {1.0f, 0.0f, 0.0f}, -170.0, 170.0, 1.0},
        JointParameters{{69.149f, -36.386f, -49.46375f},  {}, {0.0f, 0.0f, 1.0f}, -102.0,  10.0, 1.0},
        JointParameters{{170.538f, 40.332f, 50.57569f},   {}, {1.0f, 0.0f, 0.0f}, -168.0, 168.0, 1.0},
        JointParameters{{56.264f, 4.198f, -48.57995f},    {}, {0.0f, 0.0f, 1.0f},  -90.0,  90.0, 1.0},
        JointParameters{{83.785f, 31.154f, 45.6755f},     {}, {0.0f, 1.0f, 0.0f},  -89.0,  89.0, 4.0},
    };
    model.endEffectorOffset = {80.0f, -30.0f, 0.0f};
    return model;
}

QString formatAngles(const QVector<double> &angles)
{
    QStringList values;
    values.reserve(angles.size());
    for (int index = 0; index < angles.size(); ++index) {
        values.append(QStringLiteral("J%1=%2°")
                          .arg(index + 1)
                          .arg(angles[index], 0, 'f', 2));
    }
    return values.join(QStringLiteral("  "));
}

} // namespace

int main(int argc, char *argv[])
{
    QCoreApplication app(argc, argv);

    NumericalIK::Solver solver(createArmCtrlModel());
    QString validationError;
    if (!solver.isValid(&validationError)) {
        qCritical().noquote() << "模型配置错误：" << validationError;
        return 1;
    }

    const QVector<double> referenceAngles{10.0, 8.0, -12.0, -25.0, 10.0, 6.0, 5.0};
    const NumericalIK::ForwardResult referencePose = solver.forward(referenceAngles);

    NumericalIK::SolveRequest request;
    request.seedAnglesDeg = {8.0, 7.0, -10.0, -23.0, 8.0, 5.0, 3.0};
    request.targetPosition = referencePose.position;

    if (app.arguments().size() == 4) {
        bool okX = false;
        bool okY = false;
        bool okZ = false;
        const double x = app.arguments()[1].toDouble(&okX);
        const double y = app.arguments()[2].toDouble(&okY);
        const double z = app.arguments()[3].toDouble(&okZ);
        if (!okX || !okY || !okZ) {
            qCritical() << "用法：NumericalIKDemo [目标X 目标Y 目标Z]";
            return 2;
        }
        request.seedAnglesDeg.fill(0.0, solver.jointCount());
        request.targetPosition = {float(x), float(y), float(z)};
    }

    const NumericalIK::SolveResult result = solver.solve(request);

    qInfo() << "目标位置：" << request.targetPosition;
    qInfo() << "到达位置：" << result.reachedPosition;
    qInfo() << "位置误差：" << result.positionError;
    qInfo() << "迭代次数：" << result.iterations;
    qInfo().noquote() << "关节角度：" << formatAngles(result.jointAnglesDeg);
    qInfo() << "求解结果：" << (result.success ? "成功" : "未收敛");

    return result.success ? 0 : 3;
}
