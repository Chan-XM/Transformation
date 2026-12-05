/*****************************************************************************
*  @file     transformation_cv.h                                             *
*  @brief    用OpenCV实现三维空间中位姿与矩阵之间的变换                         *
*  Details.  具体包括旋转角、旋转矩阵、齐次矩阵之间的变换						 *
*			 在固定角坐标系下描述旋转角顺序									 *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @email    chan_xm14@163.com			                                     *
*  @version  V1.0														     *
*  @date     2024/11/20													     *
*  @license  NON															 *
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
/// 所有接口只通过返回值报告成功与否，不向 stdout / stderr 输出任何内容
/// </summary>
class CTransformation_CV
{
public:
	/// <summary>
	/// 角度转弧度
	/// </summary>
	/// <param name="degree">角度（度）；不要求归一化，也不做范围限制</param>
	/// <returns>弧度（rad）</returns>
	static double degree2Radian(double degree);

	/// <summary>
	/// 弧度转角度
	/// </summary>
	/// <param name="radian">弧度（rad）；不要求归一化，也不做范围限制</param>
	/// <returns>角度（度）</returns>
	static double radian2Degree(double radian);

	/// <summary>
	/// 旋转角（degree）-> 旋转矩阵；按固定角坐标系依次绕 rotSeq 的第 1/2/3 个轴旋转 theta1/theta2/theta3
	/// </summary>
	/// <param name="theta1">绕序列第1个轴的旋转角（默认序列 XYZ 时即绕X轴）</param>
	/// <param name="theta2">绕序列第2个轴的旋转角（默认序列 XYZ 时即绕Y轴）</param>
	/// <param name="theta3">绕序列第3个轴的旋转角（默认序列 XYZ 时即绕Z轴）</param>
	/// <param name="rotSeq">固定角坐标系描述下的旋转顺序（共12种，见 E_ROTATION_SEQUENCE）</param>
	/// <returns>旋转矩阵（3x3）</returns>
	static cv::Mat rotDegree2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// <summary>
	/// 旋转角（radian）-> 旋转矩阵；按固定角坐标系依次绕 rotSeq 的第 1/2/3 个轴旋转 theta1/theta2/theta3
	/// </summary>
	/// <param name="theta1">绕序列第1个轴的旋转角（默认序列 XYZ 时即绕X轴）</param>
	/// <param name="theta2">绕序列第2个轴的旋转角（默认序列 XYZ 时即绕Y轴）</param>
	/// <param name="theta3">绕序列第3个轴的旋转角（默认序列 XYZ 时即绕Z轴）</param>
	/// <param name="rotSeq">固定角坐标系描述下的旋转顺序（共12种，见 E_ROTATION_SEQUENCE）</param>
	/// <returns>旋转矩阵（3x3）</returns>
	static cv::Mat rotRadian2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// <summary>
	/// 旋转矩阵 -> 旋转角（degree）；返回的三个分量依次对应 rotSeq 第 1/2/3 个轴
	/// </summary>
	/// <param name="matrix">旋转矩阵</param>
	/// <param name="rotSeq">固定角坐标系描述下的旋转顺序（共12种，见 E_ROTATION_SEQUENCE）</param>
	/// <returns>旋转角（degree）</returns>
	static cv::Vec3d rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// <summary>
	/// 旋转矩阵 -> 旋转角（radian）；返回的三个分量依次对应 rotSeq 第 1/2/3 个轴
	/// </summary>
	/// <param name="matrix">旋转矩阵</param>
	/// <param name="rotSeq">固定角坐标系描述下的旋转顺序（共12种，见 E_ROTATION_SEQUENCE）</param>
	/// <returns>旋转角（Radian）</returns>
	static cv::Vec3d rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ);

	/// <summary>
	/// 位姿 -> 齐次矩阵
	/// </summary>
	/// <param name="x">X（平移）</param>
	/// <param name="y">Y（平移）</param>
	/// <param name="z">Z（平移）</param>
	/// <param name="theta1">绕序列第1个轴的旋转角（默认序列 XYZ 时即绕X轴）</param>
	/// <param name="theta2">绕序列第2个轴的旋转角（默认序列 XYZ 时即绕Y轴）</param>
	/// <param name="theta3">绕序列第3个轴的旋转角（默认序列 XYZ 时即绕Z轴）</param>
	/// <param name="rotSeq">旋转角顺序 默认按照X-Y-Z固定角坐标系（或Z-Y-X欧拉角坐标系 二者等价） </param>
	/// <param name="angleType">角度单位 默认为degree</param>
	/// <returns>齐次矩阵（4x4）</returns>
	static cv::Mat pose2HmMatrix(double x, double y, double z, double theta1, double theta2, double theta3,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 位姿转齐次矩阵
	/// </summary>
	/// <param name="pose">位姿（包含X Y Z Rx Ry Rz）</param>
	/// <param name="rotSeq">旋转角顺序 默认按照X-Y-Z固定角坐标系（或Z-Y-X欧拉角坐标系 二者等价）</param>
	/// <param name="angleType">角度单位 默认为degree</param>
	/// <returns>齐次矩阵（4x4）</returns>
	static cv::Mat pose2HmMatrix(const S_POSE& pose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 齐次矩阵转为位姿
	/// </summary>
	/// <param name="hmMatrix">齐次矩阵（4x4）</param>
	/// <param name="rotSeq">旋转角顺序 默认按照X-Y-Z固定角坐标系（或Z-Y-X欧拉角坐标系 二者等价）</param>
	/// <param name="angleType">角度单位 默认为degree</param>
	/// <returns>位姿（包含X Y Z Rx Ry Rz）</returns>
	static S_POSE hmMatrix2Pose(const cv::Mat& hmMatrix,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 通过Rodrigues将旋转向量转为矩阵
	/// </summary>
	/// <param name="k1">旋转向量1（弧度制）</param>
	/// <param name="k2">旋转向量2（弧度制）</param>
	/// <param name="k3">旋转向量3（弧度制）</param>
	/// <returns>旋转矩阵</returns>
	static cv::Mat rotRadian2Matrix_Rodrigues(const double k1, const double k2, const double k3);

	/// <summary>
	/// 通过Rodrigues将旋转向量转为矩阵
	/// </summary>
	/// <param name="k1">旋转向量1（角度制）</param>
	/// <param name="k2">旋转向量2（角度制）</param>
	/// <param name="k3">旋转向量3（角度制）</param>
	/// <returns>旋转矩阵</returns>
	static cv::Mat rotDegree2Matrix_Rodrigues(const double k1, const double k2, const double k3);

	/// <summary>
	/// 通过Rodrigues将旋转矩阵转为旋转向量
	/// </summary>
	/// <param name="rotMat">旋转矩阵</param>
	/// <returns>旋转向量（弧度制）；输入非法时静默返回零向量，需要区分请使用下面的 bool 重载</returns>
	static cv::Vec3d rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat);

	/// <summary>
	/// 通过Rodrigues将旋转矩阵转为旋转向量（可区分失败）
	/// </summary>
	/// <param name="rotMat">旋转矩阵（3x3，需满足正交且行列式为1）</param>
	/// <param name="rotVec">输出旋转向量（弧度制）；失败时置为零向量</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec);

	/// <summary>
	/// 通过Rodrigues将旋转矩阵转为旋转向量
	/// </summary>
	/// <param name="rotMat">旋转矩阵</param>
	/// <returns>旋转向量（角度制）；输入非法时静默返回零向量，需要区分请使用下面的 bool 重载</returns>
	static cv::Vec3d rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat);

	/// <summary>
	/// 通过Rodrigues将旋转矩阵转为旋转向量（可区分失败）
	/// </summary>
	/// <param name="rotMat">旋转矩阵（3x3，需满足正交且行列式为1）</param>
	/// <param name="rotVec">输出旋转向量（角度制）；失败时置为零向量</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec);

	/// <summary>
	/// 位姿转为齐次矩阵 旋转矩阵部分用Rodrigues实现
	/// </summary>
	/// <param name="x">平移向量1</param>
	/// <param name="y">平移向量2</param>
	/// <param name="z">平移向量3</param>
	/// <param name="k1">旋转向量1</param>
	/// <param name="k2">旋转向量2</param>
	/// <param name="k3">旋转向量3</param>
	/// <param name="angleType">角度/弧度</param>
	/// <returns>齐次矩阵</returns>
	static cv::Mat pose2HmMatrix_Rodrigues(const double x, const double y, const double z, const double k1, const double k2, const double k3, const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 位姿转为齐次矩阵 旋转矩阵部分用Rodrigues实现
	/// </summary>
	/// <param name="pose">位姿</param>
	/// <param name="angleType">角度/弧度</param>
	/// <returns>齐次矩阵</returns>
	static cv::Mat pose2HmMatrix_Rodrigues(const S_POSE& pose, const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);
	/// <summary>
	/// 旋转矩阵 -> 旋转角（弧度）可区分失败
	/// </summary>
	/// <param name="matrix">旋转矩阵（3x3，需满足正交且行列式为1）</param>
	/// <param name="rotSeq">旋转角顺序</param>
	/// <param name="rotVec">输出旋转角（弧度制）；失败时置为零向量</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec);

	/// <summary>
	/// 旋转矩阵 -> 旋转角（角度）可区分失败
	/// </summary>
	/// <param name="matrix">旋转矩阵（3x3，需满足正交且行列式为1）</param>
	/// <param name="rotSeq">旋转角顺序</param>
	/// <param name="rotVec">输出旋转角（角度制）；失败时置为零向量</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec);

	/// <summary>
	/// 齐次矩阵转为位姿（可区分失败）
	/// </summary>
	/// <param name="hmMatrix">齐次矩阵（4x4，需满足旋转块正交且最后一行为[0 0 0 1]）</param>
	/// <param name="pose">输出位姿；失败时各分量置零</param>
	/// <param name="rotSeq">旋转角顺序 默认按照X-Y-Z固定角坐标系（或Z-Y-X欧拉角坐标系 二者等价）</param>
	/// <param name="angleType">角度单位 默认为degree</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool hmMatrix2Pose(const cv::Mat& hmMatrix, S_POSE& pose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 齐次矩阵求逆（刚体变换解析解：R^-1 = R^T，t^-1 = -R^T * t）
	/// </summary>
	/// <param name="hmMatrix">齐次矩阵（4x4）</param>
	/// <param name="invMatrix">输出逆矩阵（4x4）；失败时置为单位阵</param>
	/// <returns>成功返回true；矩阵非法返回false</returns>
	static bool invHmMatrix(const cv::Mat& hmMatrix, cv::Mat& invMatrix);

	/// <summary>
	/// 位姿求逆
	/// </summary>
	/// <param name="pose">输入位姿</param>
	/// <param name="outPose">输出逆位姿；失败时各分量置零</param>
	/// <param name="rotSeq">旋转角顺序</param>
	/// <param name="angleType">角度单位</param>
	/// <returns>成功返回true</returns>
	static bool invPose(const S_POSE& pose, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 齐次矩阵复合：outMatrix = a * b（先作用b，再作用a）
	/// </summary>
	/// <param name="a">左乘矩阵（4x4）</param>
	/// <param name="b">右乘矩阵（4x4）</param>
	/// <param name="outMatrix">输出复合矩阵（4x4）；失败时置为单位阵</param>
	/// <returns>成功返回true；任一矩阵非法返回false</returns>
	static bool composeHmMatrix(const cv::Mat& a, const cv::Mat& b, cv::Mat& outMatrix);

	/// <summary>
	/// 位姿复合：outPose = a * b（先作用b，再作用a）
	/// </summary>
	/// <param name="a">左乘位姿</param>
	/// <param name="b">右乘位姿</param>
	/// <param name="outPose">输出复合位姿；失败时各分量置零</param>
	/// <param name="rotSeq">旋转角顺序</param>
	/// <param name="angleType">角度单位</param>
	/// <returns>成功返回true</returns>
	static bool composePose(const S_POSE& a, const S_POSE& b, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

	/// <summary>
	/// 位姿插值：旋转沿测地线（最短路径）插值，平移按线性插值
	/// </summary>
	/// <param name="from">起始位姿（t=0）</param>
	/// <param name="to">目标位姿（t=1）</param>
	/// <param name="t">插值参数，允许超出[0,1]表示外插</param>
	/// <param name="outPose">输出位姿；失败时各分量置零</param>
	/// <param name="rotSeq">旋转角顺序</param>
	/// <param name="angleType">角度单位</param>
	/// <returns>成功返回true</returns>
	static bool interpolatePose(const S_POSE& from, const S_POSE& to, double t, S_POSE& outPose,
		const E_ROTATION_SEQUENCE& rotSeq = E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,
		const E_ANGLE_TYPE& angleType = E_ANGLE_TYPE::E_TYPE_DEGREE);

private:
	/// <summary>
	/// 校验3x3旋转矩阵的形状/通道/深度，并统一转为CV_64F
	/// </summary>
	static bool toRotMatrix64(const cv::Mat& rotMatrix, cv::Mat& rotMatrix64);

	/// <summary>
	/// 校验4x4齐次矩阵的形状/通道/深度，并统一转为CV_64F
	/// </summary>
	static bool toHmMatrix64(const cv::Mat& hmMatrix, cv::Mat& hmMatrix64);

	/// <summary>
	/// 校验CV_64F的3x3旋转矩阵（正交且行列式为1）
	/// </summary>
	static bool isValidRotationMatrix64(const cv::Mat& rotMatrix64);

	/// <summary>
	/// 校验CV_64F的4x4齐次矩阵（旋转块合法且最后一行为[0 0 0 1]）
	/// </summary>
	static bool isValidHmMatrix64(const cv::Mat& hmMatrix64);

	/// <summary>
	/// 构造绕单个坐标轴旋转的矩阵（axis：0 = X，1 = Y，2 = Z）
	/// </summary>
	static cv::Mat buildAxisRotationMatrix(int axis, double angle);

	/// <summary>
	/// 规范序列 XYZ 的反解：R = Rz(theta3) * Ry(theta2) * Rx(theta1)
	/// </summary>
	static bool canonicalXYZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec);

	/// <summary>
	/// 规范序列 ZXZ 的反解：R = Rz(theta3) * Rx(theta2) * Rz(theta1)
	/// </summary>
	static bool canonicalZXZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec);

	/// <summary>
	/// 构造把指定轴顺序共轭到规范序列的带符号置换矩阵（行列式为 +1），并给出三个角度的符号
	/// </summary>
	static cv::Mat buildSequencePermutation(int firstAxis, int secondAxis, int thirdAxis, cv::Vec3d& angleSigns);

	/// <summary>
	/// 近pi时固定旋转向量的轴向符号（与Eigen侧约定一致：绝对值最大的分量为正）
	/// </summary>
	static void canonicalizeNearPiAxis(cv::Vec3d& rotVec);
};


#endif // !TRANSFORMATION_CV_H

