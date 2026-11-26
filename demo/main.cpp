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

namespace
{
	void printPose(const char* name, const S_POSE& pose)
	{
		std::cout << "  " << name << " = ["
			<< pose.X << ", " << pose.Y << ", " << pose.Z << " | "
			<< pose.Rx << ", " << pose.Ry << ", " << pose.Rz << "]" << std::endl;
	}
}

int main()
{
	std::cout << std::fixed << std::setprecision(4);

	// =======================================================================
	// 1) 位姿 -> 齐次矩阵 -> 位姿（Eigen 与 OpenCV 对照）
	// =======================================================================
	std::cout << "== 1) 位姿 -> 齐次矩阵 -> 位姿 ==" << std::endl;

	const S_POSE pose(300.0, 734.0, 856.0, -2.1, 1.56, 0.59);
	printPose("输入位姿", pose);

	const Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(pose);
	std::cout << "  Eigen 齐次矩阵:" << std::endl << egMatrix << std::endl;

	// 失败通过返回值报告，库内部不打印任何内容
	S_POSE restoredPose;		// S_POSE 默认构造为零位姿，便于作为输出参数
	if (CTransformation_EG::hmMatrix2Pose(egMatrix, restoredPose))
	{
		printPose("Eigen 还原位姿", restoredPose);
	}

	const cv::Mat cvMatrix = CTransformation_CV::pose2HmMatrix(pose);
	S_POSE cvRestoredPose;
	if (CTransformation_CV::hmMatrix2Pose(cvMatrix, cvRestoredPose))
	{
		printPose("OpenCV 还原位姿", cvRestoredPose);
	}

	// =======================================================================
	// 2) 旋转角 <-> 旋转矩阵（固定角坐标系的两种顺序）
	// =======================================================================
	std::cout << std::endl << "== 2) 旋转角 <-> 旋转矩阵 ==" << std::endl;

	const double angleX = 30.0, angleY = 45.0, angleZ = 60.0;
	for (int i = 0; i < 2; ++i)
	{
		const E_ROTATION_SEQUENCE rotSeq = (i == 0)
			? E_ROTATION_SEQUENCE::E_SEQ_XYZ
			: E_ROTATION_SEQUENCE::E_SEQ_ZYX;
		const char* seqName = (i == 0) ? "XYZ（等价 Z-Y-X 欧拉角）" : "ZYX（等价 X-Y-Z 欧拉角）";

		const Eigen::Matrix3d rotMatrix = CTransformation_EG::rotDegree2Matrix(angleX, angleY, angleZ, rotSeq);

		Eigen::Vector3d eulerAngles;
		if (CTransformation_EG::rotMatrix2RotDegree(rotMatrix, rotSeq, eulerAngles))
		{
			std::cout << "  " << seqName << " 往返 -> ("
				<< eulerAngles[0] << ", " << eulerAngles[1] << ", " << eulerAngles[2] << ")" << std::endl;
		}
	}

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

	S_POSE handEyePose;
	if (CTransformation_EG::hmMatrix2Pose(handEyeMatrix, handEyePose, E_ROTATION_SEQUENCE::E_SEQ_ZYX))
	{
		printPose("手眼位姿（ZYX）", handEyePose);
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
		printPose("base->cam（复合）", baseToCam);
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
		<< (CTransformation_EG::rotMatrix2RotDegree(scaledMatrix, E_ROTATION_SEQUENCE::E_SEQ_XYZ, dummyAngles)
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
