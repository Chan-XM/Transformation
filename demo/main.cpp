/*****************************************************************************
*  @file     main.cpp                                                        *
*  @brief    位姿变换库的使用示例                                              *
*  Details.  演示位姿 / 旋转矩阵 / 齐次矩阵 / Rodrigues 旋转向量之间的转换，
*            以及齐次矩阵求逆、位姿复合、位姿插值；
*            Eigen 与 OpenCV 两套实现并列对照                                  *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @date     2026/11/26                                                      *
*  @license  NON                                                             *
*****************************************************************************/

#include <iostream>
#include <iomanip>

#include "transformation_eg.h"
#include "transformation_cv.h"

int main()
{
	std::cout << std::fixed << std::setprecision(4);

	// =======================================================================
	// 1) 位姿 -> 齐次矩阵 -> 位姿（Eigen 与 OpenCV 对照）
	// =======================================================================
	std::cout << "== 1) 位姿 -> 齐次矩阵 -> 位姿 ==" << std::endl;

	const S_POSE pose(300.0, 734.0, 856.0, -2.1, 1.56, 0.59);
	std::cout << "  输入位姿 = " << pose << std::endl;

	const Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(pose);
	std::cout << "  Eigen 齐次矩阵:" << std::endl << egMatrix << std::endl;

	// 失败通过返回值报告，库内部不打印任何内容
	S_POSE restoredPose;		// S_POSE 默认构造为零位姿，便于作为输出参数
	if (CTransformation_EG::hmMatrix2Pose(egMatrix, restoredPose))
	{
		std::cout << "  Eigen 还原位姿 = " << restoredPose << std::endl;
	}

	const cv::Mat cvMatrix = CTransformation_CV::pose2HmMatrix(pose);
	S_POSE cvRestoredPose;
	if (CTransformation_CV::hmMatrix2Pose(cvMatrix, cvRestoredPose))
	{
		std::cout << "  OpenCV 还原位姿 = " << cvRestoredPose << std::endl;
	}

	// =======================================================================
	// 2) 旋转角 <-> 旋转矩阵（24 种旋转序列：固定角 12 + 欧拉角 12）
	// 角度按顺序位置解释：theta1 绕序列第 1 个轴，theta2 第 2 个，theta3 第 3 个
	// =======================================================================
	std::cout << std::endl << "== 2) 旋转角 <-> 旋转矩阵（24 种序列）==" << std::endl;
	std::cout << "  theta1=30, theta2=45, theta3=60（度）" << std::endl;
	std::cout << "  FIX = 固定角（外旋，绕固定坐标系的轴）；EULER = 欧拉角（内旋，绕自身坐标系的轴）" << std::endl;

	const E_ROTATION_SEQUENCE sequences[] =
	{
		E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, E_ROTATION_SEQUENCE::E_SEQ_FIX_XZY,
		E_ROTATION_SEQUENCE::E_SEQ_FIX_YXZ, E_ROTATION_SEQUENCE::E_SEQ_FIX_YZX,
		E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXY, E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX,
		E_ROTATION_SEQUENCE::E_SEQ_FIX_XYX, E_ROTATION_SEQUENCE::E_SEQ_FIX_XZX,
		E_ROTATION_SEQUENCE::E_SEQ_FIX_YXY, E_ROTATION_SEQUENCE::E_SEQ_FIX_YZY,
		E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ, E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_XYZ, E_ROTATION_SEQUENCE::E_SEQ_EULER_XZY,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_YXZ, E_ROTATION_SEQUENCE::E_SEQ_EULER_YZX,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_ZXY, E_ROTATION_SEQUENCE::E_SEQ_EULER_ZYX,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_XYX, E_ROTATION_SEQUENCE::E_SEQ_EULER_XZX,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_YXY, E_ROTATION_SEQUENCE::E_SEQ_EULER_YZY,
		E_ROTATION_SEQUENCE::E_SEQ_EULER_ZXZ, E_ROTATION_SEQUENCE::E_SEQ_EULER_ZYZ
	};

	for (const E_ROTATION_SEQUENCE rotSeq : sequences)
	{
		const Eigen::Matrix3d rotMatrix = CTransformation_EG::rotDegree2Matrix(30.0, 45.0, 60.0, rotSeq);

		Eigen::Vector3d eulerAngles;
		if (!CTransformation_EG::rotMatrix2RotDegree(rotMatrix, rotSeq, eulerAngles))
		{
			continue;
		}

		std::cout << "  " << std::left << std::setw(6) << rotationSequenceFrameName(rotSeq)
			<< std::setw(4) << rotationSequenceName(rotSeq)
			<< std::setw(14) << (isTaitBryanSequence(rotSeq) ? "Tait-Bryan" : "Proper Euler")
			<< "-> (" << eulerAngles[0] << ", " << eulerAngles[1] << ", " << eulerAngles[2] << ")"
			<< std::endl;
	}

	// 对应关系示例：Z-Y-X 欧拉角与 X-Y-Z 固定角完全等价（角度顺序相反）
	const Eigen::Matrix3d byEulerZyx = CTransformation_EG::rotDegree2Matrix(30.0, 45.0, 60.0, E_ROTATION_SEQUENCE::E_SEQ_EULER_ZYX);
	const Eigen::Matrix3d byFixedXyz = CTransformation_EG::rotDegree2Matrix(60.0, 45.0, 30.0, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);
	std::cout << "  EULER ZYX(30,45,60) 与 FIX XYZ(60,45,30) 的差异 = "
		<< (byEulerZyx - byFixedXyz).norm() << std::endl;

	// =======================================================================
	// 3) Rodrigues 旋转向量 <-> 旋转矩阵
	// =======================================================================
	std::cout << std::endl << "== 3) Rodrigues 旋转向量 <-> 旋转矩阵 ==" << std::endl;

	const Eigen::Vector3d rodriguesVec(0.1, 0.2, 0.3);		// 弧度制
	const Eigen::Matrix3d rodriguesMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(
		rodriguesVec.x(), rodriguesVec.y(), rodriguesVec.z());

	Eigen::Vector3d backVec;
	if (CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rodriguesMat, backVec))
	{
		std::cout << "  往返误差 = " << (backVec - rodriguesVec).norm() << std::endl;
	}

	// =======================================================================
	// 4) 手眼标定矩阵 -> 位姿（沿用原示例中的实测数据）
	// =======================================================================
	std::cout << std::endl << "== 4) 手眼矩阵 -> 位姿 ==" << std::endl;

	Eigen::Matrix4d handEyeMatrix;
	handEyeMatrix << -0.7823792128542812, -0.6224001076123106, -0.02238019967961234, 104.1779385005517,
		0.6221065415220007, -0.7826985336558441, 0.01914305118121669, -23.06481871230535,
		-0.0294315865873748, 0.001054256693534112, 0.9995662410534754, 129.5884080840378,
		0, 0, 0, 1;

	// ZYX 序列下，输出的 Rx / Ry / Rz 依次是绕 Z / Y / X 轴的转角
	S_POSE handEyePose;
	if (CTransformation_EG::hmMatrix2Pose(handEyeMatrix, handEyePose, E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX))
	{
		std::cout << "  手眼位姿（ZYX） = " << handEyePose << std::endl;
	}

	// =======================================================================
	// 5) 齐次矩阵求逆 / 位姿复合 / 位姿插值
	// =======================================================================
	std::cout << std::endl << "== 5) 求逆 / 复合 / 插值 ==" << std::endl;

	// 5.1 求逆：T * T^-1 应为单位阵
	Eigen::Matrix4d invMatrix;
	if (CTransformation_EG::invHmMatrix(egMatrix, invMatrix))
	{
		std::cout << "  inv(T) * T 与单位阵的偏差 = "
			<< (egMatrix * invMatrix - Eigen::Matrix4d::Identity()).norm() << std::endl;
	}

	// 5.2 复合：base->tcp 与 tcp->cam 串成 base->cam
	const S_POSE baseToTcp(1000.0, 0.0, 800.0, 0.0, 0.0, 30.0);
	const S_POSE tcpToCam(50.0, -20.0, 120.0, 180.0, 0.0, 90.0);

	S_POSE baseToCam;
	if (CTransformation_EG::composePose(baseToTcp, tcpToCam, baseToCam))
	{
		std::cout << "  base->cam（复合） = " << baseToCam << std::endl;
	}

	// 5.3 插值：旋转走最短路径、平移线性；t 超出 [0,1] 表示外插
	const S_POSE from(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
	const S_POSE to(200.0, 0.0, 0.0, 0.0, 0.0, 90.0);

	std::cout << "  位姿插值（X: 0 -> 200，Rz: 0 -> 90）:" << std::endl;
	for (int i = 0; i <= 4; ++i)
	{
		const double t = 0.25 * i;

		S_POSE midPose;
		if (CTransformation_EG::interpolatePose(from, to, t, midPose))
		{
			std::cout << "    t=" << t << "  X=" << midPose.X << "  Rz=" << midPose.Rz << std::endl;
		}
	}

	// =======================================================================
	// 6) 非法输入的处理：只通过返回值报告，不打印任何东西
	// =======================================================================
	std::cout << std::endl << "== 6) 非法输入的处理 ==" << std::endl;

	const Eigen::Matrix3d scaledMatrix = 1.5 * Eigen::Matrix3d::Identity();
	Eigen::Vector3d dummyAngles;
	std::cout << "  含缩放矩阵解欧拉角: "
		<< (CTransformation_EG::rotMatrix2RotDegree(scaledMatrix, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, dummyAngles)
			? "成功"
			: "被拒绝（符合预期）")
		<< std::endl;

	Eigen::Matrix4d brokenMatrix = egMatrix;
	brokenMatrix(3, 0) = 5.0;		// 破坏最后一行
	S_POSE dummyPose;
	std::cout << "  最后一行非法的齐次矩阵解位姿: "
		<< (CTransformation_EG::hmMatrix2Pose(brokenMatrix, dummyPose)
			? "成功"
			: "被拒绝（符合预期）")
		<< std::endl;

	return 0;
}
