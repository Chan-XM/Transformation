/*****************************************************************************
*  @file     transformation_cv.h                                             *
*  @brief    用 OpenCV 实现三维空间中位姿与矩阵之间的变换                    *
*  Details.  旋转角 / 旋转矩阵 / 齐次矩阵 / Rodrigues 旋转向量之间的互转，   *
*            以及齐次矩阵求逆、位姿复合、位姿插值。                          *
*            旋转序列支持 12 种轴顺序，                                      *
*            分固定角（外旋）与欧拉角（内旋）两类参考系。                    *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @email    chan_xm14@163.com                                               *
*  @version  V1.0                                                            *
*  @date     2024/11/20                                                      *
*  @license  NON                                                             *
*****************************************************************************/

#ifndef TRANSFORMATION_CV_H
#define TRANSFORMATION_CV_H

#include "common.h"

// 只引用实际用到的模块，避免把 opencv.hpp 的全部模块（dnn / video / highgui ...）拉进来：
// 本类用到 cv::Mat、cv::Mat_、cv::Rect、cv::Vec3d、cv::norm、cv::determinant（core），
// 以及 cv::Rodrigues（calib3d）。实测单个编译单元的头文件解析时间可减少约 70%。
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

/// <summary>
/// 位姿与矩阵变换（OpenCV 实现）
///
/// 公共约定（各接口不再重复说明）：
/// - 角度按顺序位置解释：theta1 / theta2 / theta3 依次绕 rotSeq 的第 1/2/3 个轴，
///   返回的角度分量也按此顺序。
/// - rotSeq：24 种旋转序列（12 种轴顺序 × 固定角 E_SEQ_FIX_* / 欧拉角 E_SEQ_EULER_*），
///   见 E_ROTATION_SEQUENCE；默认 E_SEQ_FIX_XYZ，即 theta1/2/3 分别绕 X/Y/Z 轴。
/// - angleType：角度单位，默认 degree。
/// - 矩阵入参可为 CV_32F 或 CV_64F，内部统一按 CV_64F 计算；输出矩阵均为 CV_64F。
/// - 输入校验：旋转矩阵需正交且行列式为 1；齐次矩阵另需最后一行为 [0 0 0 1]；
///   容差见 TRANSFORM_TOL::CHECK_ORTHOGONAL。
/// - 失败语义：bool 重载返回 false，并把输出置为「零位姿 / 零向量 / 单位阵」；
///   值返回版失败时静默返回对应的零值 —— 需要区分请使用 bool 重载。
/// - 原地调用：带输出参数的接口都在读完输入之后才写出参，因此 out 与 in 可以是同一个
///   对象（如 invPose(pose, pose)、interpolatePose(cur, goal, t, cur)），结果与分开写一致。
/// - 所有接口只通过返回值报告成功与否，不向 stdout / stderr 输出任何内容。
/// </summary>
class CTransformation_CV
{
public:
	/// 角度（度）转弧度；不要求归一化，也不做范围限制
	static double degree2Radian(double degree);

	/// 弧度转角度（度）；不要求归一化，也不做范围限制
	static double radian2Degree(double radian);

	/// 旋转角（度）-> 旋转矩阵；三个角度依次绕 rotSeq 的第 1/2/3 个轴
	static cv::Mat rotDegree2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// 旋转角（弧度）-> 旋转矩阵；三个角度依次绕 rotSeq 的第 1/2/3 个轴
	static cv::Mat rotRadian2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// 旋转矩阵 -> 旋转角（度）
	static cv::Vec3d rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// 旋转矩阵 -> 旋转角（弧度）
	static cv::Vec3d rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// 位姿（平移 + 三个旋转角）-> 齐次矩阵
	/// <param name="theta1">绕序列第1个轴的旋转角（默认序列下即绕X轴）</param>
	/// <param name="theta2">绕序列第2个轴的旋转角（默认序列下即绕Y轴）</param>
	/// <param name="theta3">绕序列第3个轴的旋转角（默认序列下即绕Z轴）</param>
	static cv::Mat pose2HmMatrix(double x, double y, double z, double theta1, double theta2, double theta3,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 位姿 -> 齐次矩阵
	static cv::Mat pose2HmMatrix(const S_POSE& pose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 齐次矩阵 -> 位姿
	static S_POSE hmMatrix2Pose(const cv::Mat& hmMatrix,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 旋转向量 (k1, k2, k3)（弧度）-> 旋转矩阵（Rodrigues）
	static cv::Mat rotRadian2Matrix_Rodrigues(double k1, double k2, double k3);

	/// 旋转向量 (k1, k2, k3)（度）-> 旋转矩阵（Rodrigues）
	static cv::Mat rotDegree2Matrix_Rodrigues(double k1, double k2, double k3);

	/// 旋转矩阵 -> 旋转向量（弧度，Rodrigues）；失败时静默返回零向量
	static cv::Vec3d rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat);

	/// 旋转矩阵 -> 旋转向量（弧度，Rodrigues），可区分失败
	static bool rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec);

	/// 旋转矩阵 -> 旋转向量（度，Rodrigues）；失败时静默返回零向量
	static cv::Vec3d rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat);

	/// 旋转矩阵 -> 旋转向量（度，Rodrigues），可区分失败
	static bool rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec);

	/// 位姿 -> 齐次矩阵，旋转部分用 Rodrigues 实现
	static cv::Mat pose2HmMatrix_Rodrigues(const double x, const double y, const double z, double k1, double k2, double k3, const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 位姿 -> 齐次矩阵，旋转部分用 Rodrigues 实现
	static cv::Mat pose2HmMatrix_Rodrigues(const S_POSE& pose, const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 旋转矩阵 -> 旋转角（弧度），可区分失败
	static bool rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec);

	/// 旋转矩阵 -> 旋转角（度），可区分失败
	static bool rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec);

	/// 齐次矩阵 -> 位姿，可区分失败
	static bool hmMatrix2Pose(const cv::Mat& hmMatrix, S_POSE& pose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 齐次矩阵求逆（刚体变换解析解：R^-1 = R^T，t^-1 = -R^T * t）
	static bool invHmMatrix(const cv::Mat& hmMatrix, cv::Mat& invMatrix);

	/// 位姿求逆
	static bool invPose(const S_POSE& pose, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 齐次矩阵复合：outMatrix = a * b（先作用 b，再作用 a）
	static bool composeHmMatrix(const cv::Mat& a, const cv::Mat& b, cv::Mat& outMatrix);

	/// 位姿复合：outPose = a * b（先作用 b，再作用 a）
	static bool composePose(const S_POSE& a, const S_POSE& b, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// 位姿插值：旋转沿测地线（最短路径）插值，平移线性；t 超出 [0,1] 表示外插
	static bool interpolatePose(const S_POSE& from, const S_POSE& to, double t, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

private:
	/// 校验 3x3 旋转矩阵的形状/通道/深度，并统一转为 CV_64F
	static bool toRotMatrix64(const cv::Mat& rotMatrix, cv::Mat& rotMatrix64);

	/// 校验 4x4 齐次矩阵的形状/通道/深度，并统一转为 CV_64F
	static bool toHmMatrix64(const cv::Mat& hmMatrix, cv::Mat& hmMatrix64);

	/// 校验 CV_64F 的 3x3 旋转矩阵（正交且行列式为 1）
	static bool isValidRotationMatrix64(const cv::Mat& rotMatrix64);

	/// 校验 CV_64F 的 4x4 齐次矩阵（旋转块合法且最后一行为 [0 0 0 1]）
	static bool isValidHmMatrix64(const cv::Mat& hmMatrix64);

	/// 构造绕单个坐标轴旋转的矩阵（axis：0 = X，1 = Y，2 = Z）
	static cv::Mat buildAxisRotationMatrix(int axis, double angle);

	/// 规范序列 XYZ 的反解：R = Rz(theta3) * Ry(theta2) * Rx(theta1)
	static void canonicalXYZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec);

	/// 规范序列 ZXZ 的反解：R = Rz(theta3) * Rx(theta2) * Rz(theta1)
	static void canonicalZXZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec);

	/// 把某个固定角序列共轭到规范序列所需的置换矩阵与角度符号
	struct S_CONJUGATION
	{
		cv::Mat Permutation;
		cv::Vec3d AngleSigns;
	};

	/// 取某个固定角序列的共轭信息（12 项静态表，首次调用时构造，之后直接查表）
	static const S_CONJUGATION& sequenceConjugation(E_ROTATION_SEQUENCE fixedSeq);

	/// 构造把指定轴顺序共轭到规范序列的带符号置换矩阵（行列式为 +1），并给出三个角度的符号
	/// 仅在建立 sequenceConjugation() 的静态表时使用
	static cv::Mat buildSequencePermutation(int firstAxis, int secondAxis, int thirdAxis, cv::Vec3d& angleSigns);

	/// 近 pi 时固定旋转向量的轴向符号（与 Eigen 侧一致：绝对值最大的分量为正）
	static void canonicalizeNearPiAxis(cv::Vec3d& rotVec);
};

#endif // !TRANSFORMATION_CV_H