/*****************************************************************************
*  @file     transformation_eg.cpp                                           *
*  @brief    用Eigen实现三维空间中位姿与矩阵之间的变换                          *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @email    chan_xm14@163.com			                                     *
*  @version  V1.0														     *
*  @date     2024/11/16													     *
*  @license  NON															 *
*****************************************************************************/

#include "transformation_eg.h"
#include <algorithm>
#include <array>

// 本文件与 transformation_cv.cpp 的函数结构一一对应（两份实现互为参照）。
// 修改其中一侧的行为、签名或校验时，请同步检查另一侧，避免两套实现产生差异。

double CTransformation_EG::degree2Radian(double degree)
{
	return degree * TRANSFORM_CONST::RAD_PER_DEG;
}

double CTransformation_EG::radian2Degree(double radian)
{
	return radian * TRANSFORM_CONST::DEG_PER_RAD;
}

Eigen::Matrix3d CTransformation_EG::rotDegree2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq)
{
	return CTransformation_EG::rotRadian2Matrix(
		degree2Radian(theta1), degree2Radian(theta2), degree2Radian(theta3), rotSeq);
}

Eigen::Matrix3d CTransformation_EG::rotRadian2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq)
{
	// 欧拉角（内旋）ABC 与固定角（外旋）CBA 等价、且角度顺序相反，
	// 即 EULER_ABC(t1, t2, t3) == FIX_CBA(t3, t2, t1)。
	// 因此把序列与角度同时反过来，即可完整复用下面的固定角实现
	if (isEulerRotationSequence(rotSeq))
	{
		return rotRadian2Matrix(theta3, theta2, theta1, equivalentFixedSequence(rotSeq));
	}

	// 固定角坐标系：依次绕序列给定的三个固定轴旋转 theta1 / theta2 / theta3，
	// 后作用的旋转左乘，因此 R = Rc(theta3) * Rb(theta2) * Ra(theta1)
	int firstAxis = 0, secondAxis = 1, thirdAxis = 2;
	rotationSequenceAxes(rotSeq, firstAxis, secondAxis, thirdAxis);

	return buildAxisRotationMatrix(thirdAxis, theta3)
		* buildAxisRotationMatrix(secondAxis, theta2)
		* buildAxisRotationMatrix(firstAxis, theta1);
}

Eigen::Vector3d CTransformation_EG::rotMatrix2RotDegree(const Eigen::Matrix3d& matrix, const E_ROTATION_SEQUENCE& rotSeq)
{
	return rotMatrix2RotRadian(matrix, rotSeq) * TRANSFORM_CONST::DEG_PER_RAD;
}

bool CTransformation_EG::rotMatrix2RotDegree(const Eigen::Matrix3d& matrix, const E_ROTATION_SEQUENCE& rotSeq, Eigen::Vector3d& rotVec)
{
	if (!rotMatrix2RotRadian(matrix, rotSeq, rotVec))
	{
		return false;
	}

	rotVec *= TRANSFORM_CONST::DEG_PER_RAD;
	return true;
}

Eigen::Vector3d CTransformation_EG::rotMatrix2RotRadian(const Eigen::Matrix3d& matrix, const E_ROTATION_SEQUENCE& rotSeq)
{
	Eigen::Vector3d rotVec = Eigen::Vector3d::Zero();

	// 失败时保持返回零向量；需要区分「输入非法」与「零旋转」请使用返回 bool 的重载
	rotMatrix2RotRadian(matrix, rotSeq, rotVec);

	return rotVec;
}

bool CTransformation_EG::rotMatrix2RotRadian(const Eigen::Matrix3d& matrix, const E_ROTATION_SEQUENCE& rotSeq, Eigen::Vector3d& rotVec)
{
	rotVec = Eigen::Vector3d::Zero();

	// 欧拉角（内旋）与固定角（外旋）等价：先按等价的固定角序列解出角度，再倒序即可
	if (isEulerRotationSequence(rotSeq))
	{
		Eigen::Vector3d fixedAngles = Eigen::Vector3d::Zero();
		if (!rotMatrix2RotRadian(matrix, equivalentFixedSequence(rotSeq), fixedAngles))
		{
			return false;
		}

		rotVec = Eigen::Vector3d(fixedAngles[2], fixedAngles[1], fixedAngles[0]);
		return true;
	}

	// 欧拉角反解隐含「输入是纯旋转矩阵」这一前提：含缩放或镜像的矩阵会解出无意义的角度
	if (!isValidRotationMatrix(matrix))
	{
		return false;
	}

	// 12 种序列不各写一套公式，而是用带符号置换把任意序列共轭到两个规范序列之一：
	//   Tait-Bryan（三轴互不相同）  -> 规范 XYZ
	//   Proper Euler（首尾同轴）    -> 规范 ZXZ
	// 置换矩阵的行列式取 +1（纯旋转），因此共轭不改变旋转角的大小，只需还原符号。
	// 共轭后万向锁的位置也随之落在规范序列的判断上，无需为每种序列单独处理。
	const E_ROTATION_SEQUENCE fixedSeq = rotationSequenceFixedForm(rotSeq);

	int firstAxis = 0, secondAxis = 1, thirdAxis = 2;
	rotationSequenceAxes(fixedSeq, firstAxis, secondAxis, thirdAxis);
	const bool properEuler = (firstAxis == thirdAxis);

	// 规范序列本身就是各自反解族的标准形式，共轭是空操作，直接跳过以省掉两次矩阵乘法
	Eigen::Matrix3d canonicalMatrix = matrix;
	Eigen::Vector3d angleSigns = Eigen::Vector3d::Ones();
	if (fixedSeq != E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ && fixedSeq != E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ)
	{
		const S_CONJUGATION& conjugation = sequenceConjugation(fixedSeq);
		canonicalMatrix = conjugation.Permutation * matrix * conjugation.Permutation.transpose();
		angleSigns = conjugation.AngleSigns;
	}

	Eigen::Vector3d canonicalAngles = Eigen::Vector3d::Zero();
	if (properEuler)
	{
		canonicalZXZ2Angles(canonicalMatrix, canonicalAngles);
	}
	else
	{
		canonicalXYZ2Angles(canonicalMatrix, canonicalAngles);
	}

	rotVec = Eigen::Vector3d(canonicalAngles[0] * angleSigns[0],
		canonicalAngles[1] * angleSigns[1],
		canonicalAngles[2] * angleSigns[2]);
	return true;
}

Eigen::Matrix4d CTransformation_EG::pose2HmMatrix(double x, double y, double z, double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	Eigen::Matrix4d hmMatrix = Eigen::Matrix4d::Identity();

	Eigen::Matrix3d rotMatrix;

	if (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
	{
		rotMatrix = rotDegree2Matrix(theta1, theta2, theta3, rotSeq);
	}
	else
	{
		rotMatrix = rotRadian2Matrix(theta1, theta2, theta3, rotSeq);
	}

	hmMatrix.block<3, 3>(0, 0) = rotMatrix;

	hmMatrix(0, 3) = x;
	hmMatrix(1, 3) = y;
	hmMatrix(2, 3) = z;

	return hmMatrix;
}

Eigen::Matrix4d CTransformation_EG::pose2HmMatrix(const S_POSE& pose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	return pose2HmMatrix(pose.X, pose.Y, pose.Z, pose.R1, pose.R2, pose.R3, rotSeq, angleType);
}

S_POSE CTransformation_EG::hmMatrix2Pose(const Eigen::Matrix4d& hmMatrix, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	S_POSE pose;

	// 失败时返回各分量均为零的位姿；需要区分「矩阵非法」与「零位姿」请使用返回 bool 的重载
	hmMatrix2Pose(hmMatrix, pose, rotSeq, angleType);

	return pose;
}

bool CTransformation_EG::hmMatrix2Pose(const Eigen::Matrix4d& hmMatrix, S_POSE& pose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	pose = S_POSE();

	if (!isValidHmMatrix(hmMatrix))
	{
		return false;
	}

	const Eigen::Matrix3d rotMatrix = hmMatrix.block<3, 3>(0, 0);

	Eigen::Vector3d rotAngles;
	const bool ok = (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
		? rotMatrix2RotDegree(rotMatrix, rotSeq, rotAngles)
		: rotMatrix2RotRadian(rotMatrix, rotSeq, rotAngles);
	if (!ok)
	{
		return false;
	}

	pose.X = hmMatrix(0, 3);
	pose.Y = hmMatrix(1, 3);
	pose.Z = hmMatrix(2, 3);
	pose.R1 = rotAngles[0];
	pose.R2 = rotAngles[1];
	pose.R3 = rotAngles[2];

	return true;
}

Eigen::Matrix3d CTransformation_EG::rotRadian2Matrix_Rodrigues(const double k1, const double k2, const double k3)
{
	Eigen::Vector3d rotation_vector(k1, k2, k3);		// 旋转向量
	double theta = rotation_vector.norm();				// 旋转角度

	// 角度接近0，则返回单位阵
	if (theta < TRANSFORM_TOL::BRANCH_ZERO_ANGLE)
	{
		return Eigen::Matrix3d::Identity();
	}

	// 旋转向量 归一化
	Eigen::Vector3d k = rotation_vector / theta;

	// 反对称矩阵 [k]_x
	Eigen::Matrix3d K;
	K << 0, -k.z(), k.y(),
		k.z(), 0, -k.x(),
		-k.y(), k.x(), 0;

	// Rodrigues 公式 R=I+sin(θ)[K]_x+(1-cos(θ))[K]_x^2
	Eigen::Matrix3d R = Eigen::Matrix3d::Identity()
		+ std::sin(theta) * K
		+ (1 - std::cos(theta)) * (K * K);

	return R;
}

Eigen::Matrix3d CTransformation_EG::rotDegree2Matrix_Rodrigues(const double k1, const double k2, const double k3)
{
	return rotRadian2Matrix_Rodrigues(degree2Radian(k1), degree2Radian(k2), degree2Radian(k3));
}

Eigen::Vector3d CTransformation_EG::rotMatrix2RotRadian_Rodrigues(const Eigen::Matrix3d& rotMat)
{
	Eigen::Vector3d rotVec = Eigen::Vector3d::Zero();

	// 失败时保持返回零向量；需要区分「输入非法」与「零旋转」请使用返回 bool 的重载
	rotMatrix2RotRadian_Rodrigues(rotMat, rotVec);

	return rotVec;
}

bool CTransformation_EG::rotMatrix2RotRadian_Rodrigues(const Eigen::Matrix3d& rotMat, Eigen::Vector3d& rotVec)
{
	rotVec = Eigen::Vector3d::Zero();

	if (!isValidRotationMatrix(rotMat))
	{
		return false;
	}

	// 夹取到 acos 的定义域：即使通过上面的校验，(trace - 1) / 2 仍可能略微超出 [-1, 1]
	// 不夹取时 acos 会返回 NaN，且 NaN 会一路传播到调用方
	const double cosTheta = std::max(-1.0, std::min(1.0, (rotMat.trace() - 1.0) / 2.0));

	// 计算旋转角度 theta
	const double theta = std::acos(cosTheta);

	// 如果 theta 接近 0，说明旋转矩阵接近单位矩阵，旋转向量取零向量
	if (theta < TRANSFORM_TOL::BRANCH_ZERO_ANGLE)
	{
		return true;
	}

	// 如果 theta 接近 pi，需特别处理以避免数值不稳定性
	if (std::abs(theta - M_PI) < TRANSFORM_TOL::BRANCH_NEAR_PI)
	{
		// 找到旋转轴方向：theta = pi 时 R + I = 2 * k * k^T
		// 必须取范数最大的那一列：若某分量 k_i 很小，对应列会被 O(pi - theta) 的项污染，
		// 此时归一化得到的方向误差可达 1e-2 量级
		const Eigen::Matrix3d R_plus_I = rotMat + Eigen::Matrix3d::Identity();

		int maxCol = 0;
		double maxNorm = R_plus_I.col(0).norm();
		for (int c = 1; c < 3; ++c)
		{
			const double colNorm = R_plus_I.col(c).norm();
			if (colNorm > maxNorm)
			{
				maxNorm = colNorm;
				maxCol = c;
			}
		}

		if (maxNorm < TRANSFORM_TOL::BRANCH_AXIS_ELEMENT)
		{
			// 理论上不可达：合法的旋转矩阵在 theta = pi 时必有 2 * k * k^T 的非零列
			return false;
		}

		// 固定近 pi 时的轴向符号：令绝对值最大的分量为正。
		// theta = pi 时 k 与 -k 表示同一个旋转，R + I 无法区分二者；若不固定，
		// 同一个旋转在不同输入下会返回方向相反的旋转向量，破坏插值/滤波的连续性。
		Eigen::Vector3d axis = R_plus_I.col(maxCol).normalized();
		int pivot = 0;
		for (int i = 1; i < 3; ++i)
		{
			if (std::abs(axis[i]) > std::abs(axis[pivot]))
			{
				pivot = i;
			}
		}
		if (axis[pivot] < 0.0)
		{
			axis = -axis;
		}

		rotVec = theta * axis;
		return true;
	}

	// 由反对称部分提取旋转轴：R - R^T = 2 * sin(theta) * [k]_x
	Eigen::Vector3d k;
	k.x() = rotMat(2, 1) - rotMat(1, 2);
	k.y() = rotMat(0, 2) - rotMat(2, 0);
	k.z() = rotMat(1, 0) - rotMat(0, 1);

	const double kNorm = k.norm();
	if (kNorm < TRANSFORM_TOL::BRANCH_ZERO_ANGLE)
	{
		// 正交矩阵不应进入此分支（theta 非零时 sin(theta) 必非零），仅作防御性判断
		return false;
	}

	rotVec = theta * (k / kNorm);
	return true;
}

Eigen::Vector3d CTransformation_EG::rotMatrix2RotDegree_Rodrigues(const Eigen::Matrix3d& rotMat)
{
	return rotMatrix2RotRadian_Rodrigues(rotMat) * TRANSFORM_CONST::DEG_PER_RAD;
}

bool CTransformation_EG::rotMatrix2RotDegree_Rodrigues(const Eigen::Matrix3d& rotMat, Eigen::Vector3d& rotVec)
{
	if (!rotMatrix2RotRadian_Rodrigues(rotMat, rotVec))
	{
		return false;
	}

	rotVec *= TRANSFORM_CONST::DEG_PER_RAD;
	return true;
}

Eigen::Matrix4d CTransformation_EG::pose2HmMatrix_Rodrigues(const double x, const double y, const double z, const double k1, const double k2, const double k3, const E_ANGLE_TYPE& angleType)
{
	Eigen::Matrix4d hmMatrix = Eigen::Matrix4d::Identity();

	Eigen::Matrix3d rotMatrix;

	if (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
	{
		rotMatrix = rotDegree2Matrix_Rodrigues(k1, k2, k3);
	}
	else
	{
		rotMatrix = rotRadian2Matrix_Rodrigues(k1, k2, k3);
	}

	hmMatrix.block<3, 3>(0, 0) = rotMatrix;

	hmMatrix(0, 3) = x;
	hmMatrix(1, 3) = y;
	hmMatrix(2, 3) = z;

	return hmMatrix;
}

Eigen::Matrix4d CTransformation_EG::pose2HmMatrix_Rodrigues(const S_POSE& pose, const E_ANGLE_TYPE& angleType)
{
	return pose2HmMatrix_Rodrigues(pose.X, pose.Y, pose.Z, pose.R1, pose.R2, pose.R3, angleType);
}

// ---------------------------------------------------------------------------
// 私有辅助：输入校验
// ---------------------------------------------------------------------------
bool CTransformation_EG::isValidRotationMatrix(const Eigen::Matrix3d& rotMatrix)
{
	// 正交性：R^T * R = I（isApprox 使用相对容差）
	if (!Eigen::Matrix3d::Identity().isApprox(rotMatrix.transpose() * rotMatrix, TRANSFORM_TOL::CHECK_ORTHOGONAL))
	{
		return false;
	}

	// 行列式为 1：用于排除镜像矩阵（det = -1）
	return std::abs(rotMatrix.determinant() - 1.0) <= TRANSFORM_TOL::CHECK_ORTHOGONAL;
}

bool CTransformation_EG::isValidHmMatrix(const Eigen::Matrix4d& hmMatrix)
{
	// 最后一行为 [0 0 0 1]
	const Eigen::Vector4d lastRow = hmMatrix.row(3).transpose();
	const Eigen::Vector4d expectedLastRow(0.0, 0.0, 0.0, 1.0);
	if ((lastRow - expectedLastRow).norm() > TRANSFORM_TOL::CHECK_ORTHOGONAL)
	{
		return false;
	}

	return isValidRotationMatrix(hmMatrix.block<3, 3>(0, 0));
}

// ---------------------------------------------------------------------------
// 旋转序列的通用实现：单轴旋转矩阵、两个规范序列的反解、共轭用的带符号置换
// ---------------------------------------------------------------------------
Eigen::Matrix3d CTransformation_EG::buildAxisRotationMatrix(int axis, double angle)
{
	const double c = std::cos(angle);
	const double s = std::sin(angle);

	// 三个单轴旋转均按右手系构造（与 Eigen::AngleAxisd、OpenCV 的约定一致）：
	// 沿该轴正向看去为逆时针，符号写反后矩阵依然「看起来对」，改动时请注意
	Eigen::Matrix3d rotMatrix = Eigen::Matrix3d::Identity();

	switch (axis)
	{
	case 0:		// X
		rotMatrix(1, 1) = c;	rotMatrix(1, 2) = -s;
		rotMatrix(2, 1) = s;	rotMatrix(2, 2) = c;
		break;

	case 1:		// Y
		rotMatrix(0, 0) = c;	rotMatrix(0, 2) = s;
		rotMatrix(2, 0) = -s;	rotMatrix(2, 2) = c;
		break;

	default:	// Z
		rotMatrix(0, 0) = c;	rotMatrix(0, 1) = -s;
		rotMatrix(1, 0) = s;	rotMatrix(1, 1) = c;
		break;
	}

	return rotMatrix;
}

void CTransformation_EG::canonicalXYZ2Angles(const Eigen::Matrix3d& matrix, Eigen::Vector3d& rotVec)
{
	// 规范 Tait-Bryan：R = Rz(theta3) * Ry(theta2) * Rx(theta1)
	const double R11 = matrix(0, 0), R12 = matrix(0, 1);
	const double R21 = matrix(1, 0), R22 = matrix(1, 1);
	const double R31 = matrix(2, 0), R32 = matrix(2, 1), R33 = matrix(2, 2);

	double theta1 = 0.0, theta2 = 0.0, theta3 = 0.0;

	theta2 = std::atan2(-R31, std::sqrt(R11 * R11 + R21 * R21));

	if (std::abs(theta2 - M_PI / 2) < TRANSFORM_TOL::BRANCH_GIMBAL_LOCK)
	{
		// 万向锁 theta2 = +pi/2：theta1 与 theta3 只剩组合关系，取 theta3 = 0
		theta2 = M_PI / 2;
		theta3 = 0.0;
		theta1 = std::atan2(R12, R22);
	}
	else if (std::abs(theta2 + M_PI / 2) < TRANSFORM_TOL::BRANCH_GIMBAL_LOCK)
	{
		theta2 = -M_PI / 2;
		theta3 = 0.0;
		theta1 = -std::atan2(R12, R22);
	}
	else
	{
		// 万向锁已在上方两个分支拦截，走到这里 cos(theta2) 必不为 0，可以直接相除
		theta3 = std::atan2(R21 / std::cos(theta2), R11 / std::cos(theta2));
		theta1 = std::atan2(R32 / std::cos(theta2), R33 / std::cos(theta2));
	}

	rotVec = Eigen::Vector3d(theta1, theta2, theta3);
}

void CTransformation_EG::canonicalZXZ2Angles(const Eigen::Matrix3d& matrix, Eigen::Vector3d& rotVec)
{
	// 规范 Proper Euler：R = Rz(theta3) * Rx(theta2) * Rz(theta1)
	// 其中 R33 = cos(theta2)，R13 = sin(theta3)sin(theta2)，R23 = -cos(theta3)sin(theta2)，
	// R31 = sin(theta2)sin(theta1)，R32 = sin(theta2)cos(theta1)
	const double R11 = matrix(0, 0);
	const double R13 = matrix(0, 2);
	const double R21 = matrix(1, 0);
	const double R23 = matrix(1, 2);
	const double R31 = matrix(2, 0);
	const double R32 = matrix(2, 1);
	const double R33 = matrix(2, 2);

	const double sinTheta2 = std::sqrt(R13 * R13 + R23 * R23);		// |sin(theta2)|

	double theta1 = 0.0, theta2 = 0.0, theta3 = 0.0;

	if (sinTheta2 < TRANSFORM_TOL::BRANCH_GIMBAL_LOCK)
	{
		// 万向锁 theta2 = 0 或 pi：theta1 与 theta3 只剩组合关系，取 theta1 = 0
		theta2 = (R33 > 0.0) ? 0.0 : M_PI;
		theta1 = 0.0;
		theta3 = std::atan2(R21, R11);
	}
	else
	{
		// 用 atan2(sin, cos) 而不是 acos(R33)：acos 在 ±1 附近导数发散，
		// theta2 接近 0 或 pi 时相对精度会急剧变差，atan2 在整个区间都稳定
		// 结果落在 [0, pi]
		theta2 = std::atan2(sinTheta2, R33);
		theta1 = std::atan2(R31 / sinTheta2, R32 / sinTheta2);
		theta3 = std::atan2(R13 / sinTheta2, -R23 / sinTheta2);
	}

	rotVec = Eigen::Vector3d(theta1, theta2, theta3);
}

Eigen::Matrix3d CTransformation_EG::buildSequencePermutation(int firstAxis, int secondAxis, int thirdAxis, Eigen::Vector3d& angleSigns)
{
	// 目标规范轴：Tait-Bryan 用 (X, Y, Z)，Proper Euler 用 (Z, X, Z)
	// （Proper Euler 首尾同轴，第一个与第三个因子都绕 Z 轴）
	const bool properEuler = (firstAxis == thirdAxis);

	const int targetFirst = properEuler ? 2 : 0;
	const int targetSecond = properEuler ? 0 : 1;
	const int targetThird = properEuler ? 2 : 2;

	Eigen::Matrix3d permutation = Eigen::Matrix3d::Zero();
	permutation(targetFirst, firstAxis) = 1.0;
	permutation(targetSecond, secondAxis) = 1.0;

	if (!properEuler)
	{
		permutation(targetThird, thirdAxis) = 1.0;
	}
	else
	{
		// 首尾同轴时第三个轴与第一个轴是同一个，剩下那个轴补到规范 Y 轴上
		const int remainingAxis = 3 - firstAxis - secondAxis;		// 0 + 1 + 2 == 3
		permutation(1, remainingAxis) = 1.0;
	}

	// 必须是纯旋转（行列式为 +1）：为 -1 时把第一个轴对应的列取反，
	// 此时该轴在规范坐标系里的角度取反，由 angleSigns 记录并在最后还原
	if (permutation.determinant() < 0.0)
	{
		permutation.col(firstAxis) = -permutation.col(firstAxis);
	}

	angleSigns[0] = permutation.col(firstAxis).sum();
	angleSigns[1] = permutation.col(secondAxis).sum();
	angleSigns[2] = permutation.col(thirdAxis).sum();

	return permutation;
}
// ---------------------------------------------------------------------------
// 齐次矩阵求逆 / 位姿求逆
// ---------------------------------------------------------------------------
bool CTransformation_EG::invHmMatrix(const Eigen::Matrix4d& hmMatrix, Eigen::Matrix4d& invMatrix)
{
	// 出参一律在读完入参之后才写出，因此允许 invMatrix 与 hmMatrix 是同一个对象（原地调用）。
	// 若照旧「进门先 invMatrix = Identity()」，原地调用时入参会在被读取之前就被清成单位阵，
	// 求逆的输入于是变成单位阵本身：结果合法、返回 true，纯静默错误。
	if (!isValidHmMatrix(hmMatrix))
	{
		invMatrix = Eigen::Matrix4d::Identity();
		return false;
	}

	// 刚体变换的逆有解析解：R^-1 = R^T，t^-1 = -R^T * t
	// 相比通用矩阵求逆更快，也不会因条件数恶化而失真
	const Eigen::Matrix3d rotTranspose = hmMatrix.block<3, 3>(0, 0).transpose();

	Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
	result.block<3, 3>(0, 0) = rotTranspose;
	result.block<3, 1>(0, 3) = -rotTranspose * hmMatrix.block<3, 1>(0, 3);

	invMatrix = result;
	return true;
}

bool CTransformation_EG::invPose(const S_POSE& pose, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	Eigen::Matrix4d invMatrix;
	if (!invHmMatrix(pose2HmMatrix(pose, rotSeq, angleType), invMatrix))
	{
		outPose = S_POSE();			// 出参最后才写，允许 outPose 与 pose 是同一个对象
		return false;
	}

	return hmMatrix2Pose(invMatrix, outPose, rotSeq, angleType);
}

// ---------------------------------------------------------------------------
// 齐次矩阵复合 / 位姿复合
// ---------------------------------------------------------------------------
bool CTransformation_EG::composeHmMatrix(const Eigen::Matrix4d& a, const Eigen::Matrix4d& b, Eigen::Matrix4d& outMatrix)
{
	if (!isValidHmMatrix(a) || !isValidHmMatrix(b))
	{
		outMatrix = Eigen::Matrix4d::Identity();	// 出参最后才写，允许原地调用
		return false;
	}

	// Eigen 的乘积赋值自带求值临时量，outMatrix 与 a 是同一个对象时也安全
	outMatrix = a * b;
	return true;
}

bool CTransformation_EG::composePose(const S_POSE& a, const S_POSE& b, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	Eigen::Matrix4d composedMatrix;
	if (!composeHmMatrix(pose2HmMatrix(a, rotSeq, angleType), pose2HmMatrix(b, rotSeq, angleType), composedMatrix))
	{
		outPose = S_POSE();			// 出参最后才写，允许 outPose 与 a / b 是同一个对象
		return false;
	}

	return hmMatrix2Pose(composedMatrix, outPose, rotSeq, angleType);
}

// ---------------------------------------------------------------------------
// 位姿插值
// ---------------------------------------------------------------------------
bool CTransformation_EG::interpolatePose(const S_POSE& from, const S_POSE& to, double t, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
	// 这里不预置 outPose：它可能就是 from / to 本身（原地调用），提前清零会毁掉入参。
	// 末尾的 hmMatrix2Pose 在校验失败时同样会把 outPose 置零，失败语义不变。
	const Eigen::Matrix3d fromRot = (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
		? rotDegree2Matrix(from.R1, from.R2, from.R3, rotSeq)
		: rotRadian2Matrix(from.R1, from.R2, from.R3, rotSeq);
	const Eigen::Matrix3d toRot = (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
		? rotDegree2Matrix(to.R1, to.R2, to.R3, rotSeq)
		: rotRadian2Matrix(to.R1, to.R2, to.R3, rotSeq);

	// 旋转沿测地线插值：相对旋转 R_from^T * R_to 的轴角表示保证转角落在 [0, pi]，
	// 因此 t 在 [0,1] 内走最短路径；t 超出 [0,1] 时自然退化为外插。
	// 注意：相对转角恰为 pi 时轴向符号本身不唯一，插值路径由 Eigen 的轴角实现决定。
	const Eigen::AngleAxisd relRot(fromRot.transpose() * toRot);
	const Eigen::Matrix3d rotMatrix = fromRot * Eigen::AngleAxisd(t * relRot.angle(), relRot.axis()).toRotationMatrix();

	// 平移按线性插值
	const Eigen::Vector3d position = (1.0 - t) * Eigen::Vector3d(from.X, from.Y, from.Z)
		+ t * Eigen::Vector3d(to.X, to.Y, to.Z);

	Eigen::Matrix4d hmMatrix = Eigen::Matrix4d::Identity();
	hmMatrix.block<3, 3>(0, 0) = rotMatrix;
	hmMatrix.block<3, 1>(0, 3) = position;

	return hmMatrix2Pose(hmMatrix, outPose, rotSeq, angleType);
}

const CTransformation_EG::S_CONJUGATION& CTransformation_EG::sequenceConjugation(E_ROTATION_SEQUENCE fixedSeq)
{
	// 12 种固定角序列的共轭信息只取决于轴顺序，构造一次即可复用：
	// 首次调用时建表，之后直接查表，省掉每次反解都要做的行列式与列求和
	static const std::array<S_CONJUGATION, ROTATION_SEQUENCE_COUNT> table = []()
	{
		std::array<S_CONJUGATION, ROTATION_SEQUENCE_COUNT> result;
		for (int i = 0; i < ROTATION_SEQUENCE_COUNT; ++i)
		{
			int firstAxis = 0, secondAxis = 1, thirdAxis = 2;
			rotationSequenceAxes(static_cast<E_ROTATION_SEQUENCE>(i), firstAxis, secondAxis, thirdAxis);
			result[i].Permutation = buildSequencePermutation(firstAxis, secondAxis, thirdAxis, result[i].AngleSigns);
		}
		return result;
	}();

	const int index = static_cast<int>(rotationSequenceFixedForm(fixedSeq));
	return table[index];
}