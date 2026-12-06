/*****************************************************************************
*  @file     transformation_test.cpp                                          *
*  @brief    位姿与矩阵变换的回归测试                                          *
*  Details.  覆盖旋转角、旋转矩阵、齐次矩阵、Rodrigues 旋转向量之间的往返，
*            并针对已修复的缺陷保留回归用例：
*            1) 非正交矩阵导致 acos 越界产生 NaN
*            2) OpenCV 侧 Rodrigues 逆变换传入 CV_32F / 4x4 时崩溃
*            3) 极小旋转向量被误判成零旋转（S_POSE 版角度单位漏传同属此类）
*            全部通过返回 0，否则返回失败用例个数                                *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @date     2026/11/25                                                      *
*  @license  NON                                                             *
*****************************************************************************/

#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <random>
#include <cmath>
#include <algorithm>

#include "transformation_eg.h"
#include "transformation_cv.h"

namespace
{
	int g_checked = 0;
	int g_failed = 0;
	int g_iterations = 0;		// 循环内断言累计执行的迭代次数

	void check(bool condition, const char* expr, int line)
	{
		++g_checked;
		if (!condition)
		{
			++g_failed;
			std::cout << "  [FAIL] 第 " << line << " 行: " << expr << std::endl;
		}
	}
	/// <summary>
	/// 循环内断言的聚合器
	/// 直接在循环里 CHECK 会刷出上千条重复输出，失败时反而难定位；
	/// 这里把每次迭代的结果累计起来，循环结束后只上报一次，
	/// 并给出失败次数与首次失败的迭代序号。
	/// </summary>
	class CLoopCheck
	{
	public:
		explicit CLoopCheck(std::string name) : name_(name) {}

		/// 记录一次迭代的结果
		void record(bool ok, int iteration)
		{
			++g_iterations;
			++recorded_;
			if (!ok)
			{
				if (failed_ == 0)
				{
					firstFailedIteration_ = iteration;
				}
				++failed_;
			}
		}

		/// 循环结束后统一上报（由 CHECK_LOOP 调用）
		void report(int line)
		{
			++g_checked;
			if (failed_ == 0)
			{
				return;
			}

			++g_failed;
			std::cout << "  [FAIL] 第 " << line << " 行: " << name_
				<< "  ->  " << failed_ << " / " << recorded_ << " 次失败，"
				<< "首次失败在第 " << firstFailedIteration_ << " 次迭代" << std::endl;
		}

	private:
		std::string name_;
		int recorded_ = 0;
		int failed_ = 0;
		int firstFailedIteration_ = -1;
	};

	void section(const char* title)
	{
		std::cout << std::endl << "---- " << title << " ----" << std::endl;
	}

	void info(const char* name, double value)
	{
		std::cout << "  " << name << " = " << value << std::endl;
	}

	std::mt19937 g_rng(20241125);

	double uniform(double lo, double hi)
	{
		std::uniform_real_distribution<double> dist(lo, hi);
		return dist(g_rng);
	}

	Eigen::Vector3d randomUnitVector()
	{
		Eigen::Vector3d v(uniform(-1.0, 1.0), uniform(-1.0, 1.0), uniform(-1.0, 1.0));
		if (v.norm() < 1e-6)
		{
			v = Eigen::Vector3d::UnitX();
		}
		return v.normalized();
	}
}

#define CHECK(cond) check((cond), #cond, __LINE__)
#define CHECK_LOOP(loopCheck) (loopCheck).report(__LINE__)

// ===========================================================================
// 容差常量
// ===========================================================================
static void test_tolerance_constants()
{
	section("容差常量");

	// 校验容差必须比分支阈值宽松，否则真实数据会被判为非法
	CHECK(TRANSFORM_TOL::CHECK_ORTHOGONAL >= TRANSFORM_TOL::BRANCH_ZERO_ANGLE);

	// 零角度阈值必须足够小，不能把真实存在的小旋转抹掉（回归：曾被放宽到 1e-6）
	CHECK(TRANSFORM_TOL::BRANCH_ZERO_ANGLE < 1e-9);
}

// ===========================================================================
// Eigen 侧
// ===========================================================================
static void test_eg_angle_unit()
{
	section("EG: 角度/弧度互换");

	CHECK(std::abs(CTransformation_EG::degree2Radian(180.0) - M_PI) < 1e-12);
	CHECK(std::abs(CTransformation_EG::radian2Degree(M_PI) - 180.0) < 1e-12);
	CHECK(std::abs(CTransformation_EG::radian2Degree(CTransformation_EG::degree2Radian(-37.5)) + 37.5) < 1e-12);
}

static void test_eg_euler_roundtrip(E_ROTATION_SEQUENCE rotSeq, const char* title)
{
	section(title);

	double maxErr = 0.0;
	int bad = 0;
	for (int i = 0; i < 2000; ++i)
	{
		double rx = uniform(-180.0, 180.0);
		double ry = uniform(-80.0, 80.0);		// 避开万向锁
		double rz = uniform(-180.0, 180.0);

		Eigen::Matrix3d rotMat = CTransformation_EG::rotDegree2Matrix(rx, ry, rz, rotSeq);
		Eigen::Vector3d angles = CTransformation_EG::rotMatrix2RotDegree(rotMat, rotSeq);

		double err = std::max(std::max(std::abs(angles[0] - rx), std::abs(angles[1] - ry)), std::abs(angles[2] - rz));
		maxErr = std::max(maxErr, err);
		if (err > 1e-8)
		{
			++bad;
		}
	}

	info("最大角度误差(度)", maxErr);
	CHECK(bad == 0);
}

static void test_eg_gimbal_lock()
{
	section("EG: 万向锁 ry = ±90");

	for (int s = 0; s < 2; ++s)
	{
		E_ROTATION_SEQUENCE rotSeq = (s == 0) ? E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ : E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;

		for (int t = 0; t < 2; ++t)
		{
			double ry = (t == 0) ? 90.0 : -90.0;

			Eigen::Matrix3d rotMat = CTransformation_EG::rotDegree2Matrix(30.0, ry, 45.0, rotSeq);
			Eigen::Vector3d angles = CTransformation_EG::rotMatrix2RotDegree(rotMat, rotSeq);
			Eigen::Matrix3d rebuild = CTransformation_EG::rotDegree2Matrix(angles[0], angles[1], angles[2], rotSeq);

			CHECK((rebuild - rotMat).norm() < 1e-12);
			CHECK(std::abs(angles[1] - ry) < 1e-9);
		}
	}
}

static void test_eg_pose_roundtrip()
{
	section("EG: 位姿 -> 齐次矩阵 -> 位姿");

	for (int s = 0; s < 2; ++s)
	{
		E_ROTATION_SEQUENCE rotSeq = (s == 0) ? E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ : E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;

		double maxErr = 0.0;
		for (int i = 0; i < 1000; ++i)
		{
			S_POSE in(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
				uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));

			Eigen::Matrix4d hmMatrix = CTransformation_EG::pose2HmMatrix(in, rotSeq);
			S_POSE out = CTransformation_EG::hmMatrix2Pose(hmMatrix, rotSeq);

			double err = std::max(std::max(std::abs(out.X - in.X), std::abs(out.Y - in.Y)), std::abs(out.Z - in.Z));
			err = std::max(err, std::max(std::max(std::abs(out.R1 - in.R1), std::abs(out.R2 - in.R2)), std::abs(out.R3 - in.R3)));
			maxErr = std::max(maxErr, err);
		}

		info("最大位姿误差", maxErr);
		CHECK(maxErr < 1e-8);
	}
}

static void test_eg_rodrigues_roundtrip()
{
	section("EG: Rodrigues 往返");

	double maxErr = 0.0;
	int rejected = 0;
	for (int i = 0; i < 2000; ++i)
	{
		double theta = uniform(-(M_PI - 0.1), (M_PI - 0.1));		// 避开 ±pi 的表示二义性
		Eigen::Vector3d rotVec = theta * randomUnitVector();

		Eigen::Matrix3d rotMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(rotVec.x(), rotVec.y(), rotVec.z());

		Eigen::Vector3d back;
		if (!CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rotMat, back))
		{
			++rejected;
			continue;
		}
		maxErr = std::max(maxErr, (back - rotVec).norm());
	}

	info("最大旋转向量误差(rad)", maxErr);
	CHECK(rejected == 0);
	CHECK(maxErr < 1e-9);
}

static void test_eg_rodrigues_near_pi()
{
	section("EG: Rodrigues 近 pi");

	// 普通分支：离 pi 足够远，轴向与角度都应准确
	CLoopCheck okCheck("普通分支：Rodrigues 逆变换应全部成功");
	CLoopCheck finiteCheck("普通分支：结果不应出现 NaN");

	double maxErr = 0.0;
	for (int i = 0; i < 1000; ++i)
	{
		double theta = M_PI - uniform(1e-4, 1e-3);
		Eigen::Vector3d rotVec = theta * randomUnitVector();
		Eigen::Matrix3d rotMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(rotVec.x(), rotVec.y(), rotVec.z());

		Eigen::Vector3d back;
		const bool ok = CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rotMat, back);
		okCheck.record(ok, i);
		if (!ok)
		{
			continue;			// 失败时输出为零向量，重建无意义
		}

		finiteCheck.record(!back.hasNaN(), i);

		Eigen::Matrix3d rebuild = CTransformation_EG::rotRadian2Matrix_Rodrigues(back.x(), back.y(), back.z());
		maxErr = std::max(maxErr, (rebuild - rotMat).norm());
	}
	CHECK_LOOP(okCheck);
	CHECK_LOOP(finiteCheck);
	info("矩阵重建误差(普通分支)", maxErr);
	CHECK(maxErr < 1e-9);

	// 特殊分支：与 pi 的差值小于 BRANCH_NEAR_PI
	// 注意：R + I = 2*k*k^T 对 k 与 -k 不可区分，因此轴向符号二义，此处只要求矩阵可重建
	CLoopCheck piOkCheck("pi 分支：Rodrigues 逆变换应全部成功");
	CLoopCheck piFiniteCheck("pi 分支：结果不应出现 NaN");

	double maxErrPi = 0.0;
	for (int i = 0; i < 1000; ++i)
	{
		double theta = M_PI - uniform(0.0, 1e-7);
		Eigen::Vector3d rotVec = theta * randomUnitVector();
		Eigen::Matrix3d rotMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(rotVec.x(), rotVec.y(), rotVec.z());

		Eigen::Vector3d back;
		const bool ok = CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rotMat, back);
		piOkCheck.record(ok, i);
		if (!ok)
		{
			continue;
		}

		piFiniteCheck.record(!back.hasNaN(), i);

		Eigen::Matrix3d rebuild = CTransformation_EG::rotRadian2Matrix_Rodrigues(back.x(), back.y(), back.z());
		maxErrPi = std::max(maxErrPi, (rebuild - rotMat).norm());
	}
	CHECK_LOOP(piOkCheck);
	CHECK_LOOP(piFiniteCheck);
	info("矩阵重建误差(pi 分支)", maxErrPi);
	CHECK(maxErrPi < 1e-5);
}

static void test_eg_small_angle()
{
	section("EG: 极小旋转不应被抹成零（回归）");

	Eigen::Vector3d axis = Eigen::Vector3d(0.6, 0.0, 0.8);
	double theta = 9e-7;						// 小于曾被错误放宽到的 1e-6

	Eigen::Matrix3d rotMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(theta * axis.x(), theta * axis.y(), theta * axis.z());

	// 正向：矩阵必须真的偏离单位阵，而不是被直接判成单位阵
	CHECK((rotMat - Eigen::Matrix3d::Identity()).norm() > 0.5 * theta);

	// 反向：模长应能还原（acos 在小角度处精度有限，误差约 1e-10 量级）
	Eigen::Vector3d back;
	CHECK(CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rotMat, back));
	CHECK(std::abs(back.norm() - theta) < 1e-8);
	info("还原的角度(rad)", back.norm());
}

static void test_eg_nan_vanish()
{
	section("EG: 非正交矩阵不应产生 NaN（回归）");

	// 该矩阵可以通过正交性/行列式校验，但 (trace - 1) / 2 会略微大于 1
	Eigen::Matrix3d stretched = (1.0 + 3e-7) * Eigen::Matrix3d::Identity();

	Eigen::Vector3d rotVec;
	CHECK(CTransformation_EG::rotMatrix2RotRadian_Rodrigues(stretched, rotVec));
	CHECK(!rotVec.hasNaN());

	// 兼容接口同样不应返回 NaN
	CHECK(!CTransformation_EG::rotMatrix2RotRadian_Rodrigues(stretched).hasNaN());
	CHECK(!CTransformation_EG::rotMatrix2RotDegree_Rodrigues(stretched).hasNaN());

	// 明显非正交的矩阵应被判为非法
	Eigen::Vector3d bad;
	CHECK(!CTransformation_EG::rotMatrix2RotRadian_Rodrigues(1.00001 * Eigen::Matrix3d::Identity(), bad));
	CHECK(!bad.hasNaN());
}

static void test_eg_invalid_input()
{
	section("EG: 非法输入可被区分（回归）");

	// 随机矩阵不是旋转矩阵
	Eigen::Vector3d rotVec(7.0, 8.0, 9.0);
	CHECK(!CTransformation_EG::rotMatrix2RotRadian_Rodrigues(Eigen::Matrix3d::Random(), rotVec));
	CHECK(rotVec.norm() == 0.0);				// 失败时输出被清零

	// 单位阵是合法输入，结果为零旋转
	Eigen::Vector3d zero(7.0, 8.0, 9.0);
	CHECK(CTransformation_EG::rotMatrix2RotRadian_Rodrigues(Eigen::Matrix3d::Identity(), zero));
	CHECK(zero.norm() == 0.0);

	// 行列式为 -1 的镜像矩阵应被判为非法
	Eigen::Matrix3d mirrored = Eigen::Matrix3d::Identity();
	mirrored(0, 0) = -1.0;
	CHECK(!CTransformation_EG::rotMatrix2RotRadian_Rodrigues(mirrored, rotVec));

	// 角度制接口同样可区分
	CHECK(!CTransformation_EG::rotMatrix2RotDegree_Rodrigues(Eigen::Matrix3d::Random(), rotVec));
}

static void test_eg_rodrigues_pose_angle_type()
{
	section("EG: S_POSE 版 Rodrigues 的角度单位透传（回归）");

	S_POSE poseRadian(1.0, 2.0, 3.0, 0.0, 0.0, M_PI / 2);
	S_POSE poseDegree(1.0, 2.0, 3.0, 0.0, 0.0, 90.0);

	Eigen::Matrix4d byRadian = CTransformation_EG::pose2HmMatrix_Rodrigues(poseRadian, E_ANGLE_TYPE::E_TYPE_RADIAN);
	Eigen::Matrix4d byDegree = CTransformation_EG::pose2HmMatrix_Rodrigues(poseDegree, E_ANGLE_TYPE::E_TYPE_DEGREE);

	CHECK((byRadian - byDegree).norm() < 1e-12);

	// 绕 Z 轴 90 度：R = [0 -1 0; 1 0 0; 0 0 1]
	CHECK(std::abs(byRadian(0, 1) + 1.0) < 1e-12);
	CHECK(std::abs(byRadian(1, 0) - 1.0) < 1e-12);
}

// ===========================================================================
// OpenCV 侧
// ===========================================================================
static void test_cv_euler_roundtrip()
{
	section("CV: 欧拉角往返");

	double maxErr = 0.0;
	for (int i = 0; i < 2000; ++i)
	{
		double rx = uniform(-180.0, 180.0);
		double ry = uniform(-80.0, 80.0);
		double rz = uniform(-180.0, 180.0);

		for (int s = 0; s < 2; ++s)
		{
			E_ROTATION_SEQUENCE rotSeq = (s == 0) ? E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ : E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;

			cv::Mat rotMat = CTransformation_CV::rotDegree2Matrix(rx, ry, rz, rotSeq);
			cv::Vec3d angles = CTransformation_CV::rotMatrix2RotDegree(rotMat, rotSeq);

			double err = std::max(std::max(std::abs(angles[0] - rx), std::abs(angles[1] - ry)), std::abs(angles[2] - rz));
			maxErr = std::max(maxErr, err);
		}
	}

	info("最大角度误差(度)", maxErr);
	CHECK(maxErr < 1e-8);
}

static void test_cv_gimbal_lock()
{
	section("CV: 万向锁 ry = ±90");

	for (int s = 0; s < 2; ++s)
	{
		E_ROTATION_SEQUENCE rotSeq = (s == 0) ? E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ : E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;

		for (int t = 0; t < 2; ++t)
		{
			double ry = (t == 0) ? 90.0 : -90.0;

			cv::Mat rotMat = CTransformation_CV::rotDegree2Matrix(30.0, ry, 45.0, rotSeq);
			cv::Vec3d angles = CTransformation_CV::rotMatrix2RotDegree(rotMat, rotSeq);
			cv::Mat rebuild = CTransformation_CV::rotDegree2Matrix(angles[0], angles[1], angles[2], rotSeq);

			CHECK(cv::norm(rebuild - rotMat) < 1e-12);
			CHECK(std::abs(angles[1] - ry) < 1e-9);
		}
	}
}

// 回归：反解不得改写调用者的输入矩阵。
// 曾经的实现先让规范矩阵与入参共用缓冲区，再对同一缓冲区做共轭乘法，
// OpenCV 就地复用该缓冲，导致角度解对了、但入参被悄悄改写成规范形式，
// 调用方拿它和重建矩阵比对必然失败（且只有非规范序列触发）。
static void test_cv_inverse_keeps_input()
{
	section("CV: 反解不改写入参矩阵");

	const E_ROTATION_SEQUENCE rotSeqs[] = {
		E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ,     // 规范 Tait-Bryan：不共轭
		E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ,     // 规范 Proper Euler：不共轭
		E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX,     // 非规范 Tait-Bryan：走共轭
		E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ,     // 非规范 Proper Euler：走共轭
		E_ROTATION_SEQUENCE::E_SEQ_EULER_XYZ,   // 欧拉角序列：先换算成等价固定角
	};

	double maxErr = 0.0;
	for (int s = 0; s < 5; ++s)
	{
		const cv::Mat rotMat = CTransformation_CV::rotDegree2Matrix(30.0, 40.0, 50.0, rotSeqs[s]);
		const cv::Mat before = rotMat.clone();

		cv::Vec3d angles;
		CHECK(CTransformation_CV::rotMatrix2RotDegree(rotMat, rotSeqs[s], angles));
		maxErr = std::max(maxErr, cv::norm(rotMat - before));

		const cv::Mat rebuild = CTransformation_CV::rotDegree2Matrix(angles[0], angles[1], angles[2], rotSeqs[s]);
		CHECK(cv::norm(rebuild - before) < 1e-12);

		// CV_32F 入参走的是转换路径（内部新建 CV_64F），同样不允许被改写
		cv::Mat rotMat32;
		rotMat.convertTo(rotMat32, CV_32F);
		const cv::Mat before32 = rotMat32.clone();

		CHECK(CTransformation_CV::rotMatrix2RotDegree(rotMat32, rotSeqs[s], angles));
		maxErr = std::max(maxErr, cv::norm(rotMat32 - before32));
	}

	info("反解前后入参最大差异", maxErr);
	CHECK(maxErr == 0.0);
}

static void test_cv_pose_roundtrip()
{
	section("CV: 位姿 -> 齐次矩阵 -> 位姿");

	double maxErr = 0.0;
	for (int i = 0; i < 1000; ++i)
	{
		S_POSE in(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));

		cv::Mat hmMatrix = CTransformation_CV::pose2HmMatrix(in);
		S_POSE out = CTransformation_CV::hmMatrix2Pose(hmMatrix);

		double err = std::max(std::max(std::abs(out.X - in.X), std::abs(out.Y - in.Y)), std::abs(out.Z - in.Z));
		err = std::max(err, std::max(std::max(std::abs(out.R1 - in.R1), std::abs(out.R2 - in.R2)), std::abs(out.R3 - in.R3)));
		maxErr = std::max(maxErr, err);
	}

	info("最大位姿误差", maxErr);
	CHECK(maxErr < 1e-8);
}

static void test_cv_rodrigues_input_types()
{
	section("CV: Rodrigues 逆变换的输入类型（回归）");

	cv::Mat rotMat64 = (cv::Mat_<double>(3, 3) <<
		0.0, -1.0, 0.0,
		1.0, 0.0, 0.0,
		0.0, 0.0, 1.0);						// 绕 Z 轴 90 度
	cv::Mat rotMat32;
	rotMat64.convertTo(rotMat32, CV_32F);

	// CV_64F：正常路径
	cv::Vec3d vec64;
	CHECK(CTransformation_CV::rotMatrix2RotRadian_Rodrigues(rotMat64, vec64));
	CHECK(std::abs(vec64[0]) < 1e-12 && std::abs(vec64[1]) < 1e-12);
	CHECK(std::abs(vec64[2] - M_PI / 2) < 1e-12);

	// CV_32F：曾经因 at<double> 读 float 数据而抛异常
	bool threw32 = false;
	cv::Vec3d vec32;
	bool ok32 = false;
	try
	{
		ok32 = CTransformation_CV::rotMatrix2RotRadian_Rodrigues(rotMat32, vec32);
	}
	catch (const cv::Exception&)
	{
		threw32 = true;
	}
	CHECK(!threw32);
	CHECK(ok32);
	CHECK(cv::norm(vec32 - vec64) < 1e-6);

	// 4x4：曾经直接抛 cv::Exception
	bool threw44 = false;
	bool ok44 = true;
	cv::Vec3d vec44;
	try
	{
		ok44 = CTransformation_CV::rotMatrix2RotRadian_Rodrigues(cv::Mat::eye(4, 4, CV_64F), vec44);
	}
	catch (const cv::Exception&)
	{
		threw44 = true;
	}
	CHECK(!threw44);
	CHECK(!ok44);

	// 非旋转矩阵应被判为非法
	cv::Vec3d vecBad;
	CHECK(!CTransformation_CV::rotMatrix2RotRadian_Rodrigues(1.00001 * cv::Mat::eye(3, 3, CV_64F), vecBad));
	CHECK(!CTransformation_CV::rotMatrix2RotDegree_Rodrigues(cv::Mat::eye(4, 4, CV_64F), vecBad));
}

static void test_cv_rodrigues_roundtrip()
{
	section("CV: Rodrigues 往返");

	double maxErr = 0.0;
	int rejected = 0;
	for (int i = 0; i < 2000; ++i)
	{
		double theta = uniform(-(M_PI - 0.1), (M_PI - 0.1));
		Eigen::Vector3d unit = randomUnitVector();
		Eigen::Vector3d rotVec = theta * unit;

		cv::Mat rotMat = CTransformation_CV::rotRadian2Matrix_Rodrigues(rotVec.x(), rotVec.y(), rotVec.z());

		cv::Vec3d back;
		if (!CTransformation_CV::rotMatrix2RotRadian_Rodrigues(rotMat, back))
		{
			++rejected;
			continue;
		}
		double err = std::sqrt((back[0] - rotVec.x()) * (back[0] - rotVec.x())
			+ (back[1] - rotVec.y()) * (back[1] - rotVec.y())
			+ (back[2] - rotVec.z()) * (back[2] - rotVec.z()));
		maxErr = std::max(maxErr, err);
	}

	info("最大旋转向量误差(rad)", maxErr);
	CHECK(rejected == 0);
	CHECK(maxErr < 1e-9);
}

static void test_cv_rodrigues_pose_angle_type()
{
	section("CV: S_POSE 版 Rodrigues 的角度单位透传");

	S_POSE poseRadian(1.0, 2.0, 3.0, 0.0, 0.0, M_PI / 2);
	S_POSE poseDegree(1.0, 2.0, 3.0, 0.0, 0.0, 90.0);

	cv::Mat byRadian = CTransformation_CV::pose2HmMatrix_Rodrigues(poseRadian, E_ANGLE_TYPE::E_TYPE_RADIAN);
	cv::Mat byDegree = CTransformation_CV::pose2HmMatrix_Rodrigues(poseDegree, E_ANGLE_TYPE::E_TYPE_DEGREE);

	CHECK(cv::norm(byRadian - byDegree) < 1e-12);
	CHECK(std::abs(byRadian.at<double>(0, 1) + 1.0) < 1e-12);
	CHECK(std::abs(byRadian.at<double>(1, 0) - 1.0) < 1e-12);
}

// ===========================================================================
// 两套实现的一致性
// ===========================================================================
static void test_eg_cv_consistency()
{
	section("EG 与 CV 结果一致性");

	double maxPoseErr = 0.0;
	double maxMatrixErr = 0.0;
	for (int i = 0; i < 1000; ++i)
	{
		double x = uniform(-1000.0, 1000.0);
		double y = uniform(-1000.0, 1000.0);
		double z = uniform(-1000.0, 1000.0);
		double rx = uniform(-180.0, 180.0);
		double ry = uniform(-80.0, 80.0);
		double rz = uniform(-180.0, 180.0);

		S_POSE pose(x, y, z, rx, ry, rz);

		for (int s = 0; s < 2; ++s)
		{
			E_ROTATION_SEQUENCE rotSeq = (s == 0) ? E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ : E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;

			Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(pose, rotSeq);
			cv::Mat cvMatrix = CTransformation_CV::pose2HmMatrix(pose, rotSeq);

			for (int r = 0; r < 4; ++r)
			{
				for (int c = 0; c < 4; ++c)
				{
					maxMatrixErr = std::max(maxMatrixErr, std::abs(egMatrix(r, c) - cvMatrix.at<double>(r, c)));
				}
			}

			S_POSE egPose = CTransformation_EG::hmMatrix2Pose(egMatrix, rotSeq);
			S_POSE cvPose = CTransformation_CV::hmMatrix2Pose(cvMatrix, rotSeq);

			double err = std::max(std::max(std::abs(egPose.X - cvPose.X), std::abs(egPose.Y - cvPose.Y)), std::abs(egPose.Z - cvPose.Z));
			err = std::max(err, std::max(std::max(std::abs(egPose.R1 - cvPose.R1), std::abs(egPose.R2 - cvPose.R2)), std::abs(egPose.R3 - cvPose.R3)));
			maxPoseErr = std::max(maxPoseErr, err);
		}
	}

	info("齐次矩阵最大差异", maxMatrixErr);
	info("位姿最大差异", maxPoseErr);
	CHECK(maxMatrixErr < 1e-9);
	CHECK(maxPoseErr < 1e-6);
}


// ===========================================================================
// A4：欧拉角反解的正交性校验
// ===========================================================================
static void test_euler_validation()
{
	section("EG/CV: 欧拉角反解的正交性校验（回归）");

	// 1.5 倍缩放矩阵：以前静默返回零旋转，现在应判为非法
	const Eigen::Matrix3d scaled = 1.5 * Eigen::Matrix3d::Identity();

	Eigen::Vector3d angles(7.0, 8.0, 9.0);
	CHECK(!CTransformation_EG::rotMatrix2RotDegree(scaled, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, angles));
	CHECK(angles.norm() == 0.0);
	CHECK(!CTransformation_EG::rotMatrix2RotRadian(scaled, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, angles));

	// 镜像矩阵（行列式为 -1）同样非法
	Eigen::Matrix3d mirrored = Eigen::Matrix3d::Identity();
	mirrored(0, 0) = -1.0;
	CHECK(!CTransformation_EG::rotMatrix2RotDegree(mirrored, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, angles));

	// 合法矩阵仍应正常解算
	const Eigen::Matrix3d valid = CTransformation_EG::rotDegree2Matrix(10.0, 20.0, 30.0);
	CHECK(CTransformation_EG::rotMatrix2RotDegree(valid, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, angles));
	CHECK(std::abs(angles[0] - 10.0) < 1e-9);
	CHECK(std::abs(angles[1] - 20.0) < 1e-9);
	CHECK(std::abs(angles[2] - 30.0) < 1e-9);

	// 兼容接口在非法输入下返回零向量
	CHECK(CTransformation_EG::rotMatrix2RotDegree(scaled).norm() == 0.0);

	// OpenCV 侧行为一致
	cv::Mat cvScaled = 1.5 * cv::Mat::eye(3, 3, CV_64F);
	cv::Vec3d cvAngles(7.0, 8.0, 9.0);
	CHECK(!CTransformation_CV::rotMatrix2RotDegree(cvScaled, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, cvAngles));
	CHECK(cv::norm(cvAngles) == 0.0);

	cv::Mat cvValid = CTransformation_CV::rotDegree2Matrix(10.0, 20.0, 30.0);
	CHECK(CTransformation_CV::rotMatrix2RotDegree(cvValid, E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, cvAngles));
	CHECK(std::abs(cvAngles[1] - 20.0) < 1e-9);
}

// ===========================================================================
// A5：齐次矩阵最后一行校验
// ===========================================================================
static void test_hm_matrix_validation()
{
	section("EG/CV: 齐次矩阵的最后一行校验（回归）");

	const S_POSE source(1.0, 2.0, 3.0, 10.0, 20.0, 30.0);

	// 合法矩阵
	Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(source);
	S_POSE pose;
	CHECK(CTransformation_EG::hmMatrix2Pose(egMatrix, pose));
	CHECK(std::abs(pose.X - 1.0) < 1e-9);
	CHECK(std::abs(pose.R3 - 30.0) < 1e-9);

	// 最后一行非法
	Eigen::Matrix4d badEg = egMatrix;
	badEg(3, 0) = 5.0;
	CHECK(!CTransformation_EG::hmMatrix2Pose(badEg, pose));
	CHECK(pose.X == 0.0 && pose.R3 == 0.0);					// 失败时清零
	CHECK(CTransformation_EG::hmMatrix2Pose(badEg).X == 0.0);	// 兼容接口

	// 旋转块带缩放
	Eigen::Matrix4d scaledEg = egMatrix;
	scaledEg.block<3, 3>(0, 0) *= 1.5;
	CHECK(!CTransformation_EG::hmMatrix2Pose(scaledEg, pose));

	// OpenCV 侧
	cv::Mat cvMatrix = CTransformation_CV::pose2HmMatrix(source);
	CHECK(CTransformation_CV::hmMatrix2Pose(cvMatrix, pose));
	CHECK(std::abs(pose.X - 1.0) < 1e-9);

	cv::Mat badCv = cvMatrix.clone();
	badCv.at<double>(3, 0) = 5.0;
	CHECK(!CTransformation_CV::hmMatrix2Pose(badCv, pose));
	CHECK(pose.X == 0.0);

	// CV_32F 的齐次矩阵仍应可用（内部统一转 CV_64F）
	cv::Mat cv32;
	cvMatrix.convertTo(cv32, CV_32F);
	CHECK(CTransformation_CV::hmMatrix2Pose(cv32, pose));
	CHECK(std::abs(pose.R3 - 30.0) < 1e-4);
}

// ===========================================================================
// A7：近 pi 的轴向符号固定
// ===========================================================================
static void test_near_pi_axis_sign()
{
	section("EG/CV: 近 pi 的轴向符号固定（回归）");

	CLoopCheck egOkCheck("EG: 近 pi 用例的逆变换应全部成功");
	CLoopCheck cvOkCheck("CV: 近 pi 用例的逆变换应全部成功");

	int egBadSign = 0;
	int cvBadSign = 0;
	int mismatch = 0;
	double maxRebuildErr = 0.0;

	for (int i = 0; i < 500; ++i)
	{
		const Eigen::Vector3d axis = randomUnitVector();
		const double theta = M_PI - uniform(0.0, 1e-7);
		const Eigen::Matrix3d rotMat = CTransformation_EG::rotRadian2Matrix_Rodrigues(theta * axis.x(), theta * axis.y(), theta * axis.z());

		Eigen::Vector3d egVec;
		const bool egOk = CTransformation_EG::rotMatrix2RotRadian_Rodrigues(rotMat, egVec);
		egOkCheck.record(egOk, i);
		if (!egOk)
		{
			continue;
		}

		// 约定：绝对值最大的分量为正
		int pivot = 0;
		for (int k = 1; k < 3; ++k)
		{
			if (std::abs(egVec[k]) > std::abs(egVec[pivot]))
			{
				pivot = k;
			}
		}
		if (egVec[pivot] <= 0.0)
		{
			++egBadSign;
		}

		const Eigen::Matrix3d rebuild = CTransformation_EG::rotRadian2Matrix_Rodrigues(egVec.x(), egVec.y(), egVec.z());
		maxRebuildErr = std::max(maxRebuildErr, (rebuild - rotMat).norm());

		// OpenCV 侧应给出同一轴向约定
		cv::Mat rotMatCv3(3, 3, CV_64F);
		for (int r = 0; r < 3; ++r)
		{
			for (int c = 0; c < 3; ++c)
			{
				rotMatCv3.at<double>(r, c) = rotMat(r, c);
			}
		}

		cv::Vec3d cvVec;
		const bool cvOk = CTransformation_CV::rotMatrix2RotRadian_Rodrigues(rotMatCv3, cvVec);
		cvOkCheck.record(cvOk, i);
		if (!cvOk)
		{
			continue;
		}

		int pivotCv = 0;
		for (int k = 1; k < 3; ++k)
		{
			if (std::abs(cvVec[k]) > std::abs(cvVec[pivotCv]))
			{
				pivotCv = k;
			}
		}
		if (cvVec[pivotCv] <= 0.0)
		{
			++cvBadSign;
		}

		const Eigen::Vector3d diff(egVec[0] - cvVec[0], egVec[1] - cvVec[1], egVec[2] - cvVec[2]);
		if (diff.norm() > 1e-4)
		{
			++mismatch;
		}
	}

	CHECK_LOOP(egOkCheck);
	CHECK_LOOP(cvOkCheck);
	info("矩阵重建最大误差", maxRebuildErr);
	CHECK(maxRebuildErr < 1e-5);
	CHECK(egBadSign == 0);
	CHECK(cvBadSign == 0);
	CHECK(mismatch == 0);
}

// 便于把 Eigen 矩阵与 cv::Mat 做对比
static cv::Mat eigenToCvMat3(const Eigen::Matrix3d& matrix)
{
	cv::Mat out(3, 3, CV_64F);
	for (int r = 0; r < 3; ++r)
	{
		for (int c = 0; c < 3; ++c)
		{
			out.at<double>(r, c) = matrix(r, c);
		}
	}
	return out;
}

static cv::Mat eigenToCvMat4(const Eigen::Matrix4d& matrix)
{
	cv::Mat out(4, 4, CV_64F);
	for (int r = 0; r < 4; ++r)
	{
		for (int c = 0; c < 4; ++c)
		{
			out.at<double>(r, c) = matrix(r, c);
		}
	}
	return out;
}

static double maxAbsDiff(const S_POSE& a, const S_POSE& b)
{
	return std::max(std::max(std::max(std::abs(a.X - b.X), std::abs(a.Y - b.Y)), std::abs(a.Z - b.Z)),
		std::max(std::max(std::abs(a.R1 - b.R1), std::abs(a.R2 - b.R2)), std::abs(a.R3 - b.R3)));
}

// ===========================================================================
// C1：齐次矩阵求逆 / 位姿求逆
// ===========================================================================
static void test_inverse()
{
	section("EG/CV: 齐次矩阵求逆与位姿求逆");

	CLoopCheck egInvCheck("EG: invHmMatrix 应全部成功");
	CLoopCheck egInvPoseCheck("EG: invPose 应全部成功");
	CLoopCheck cvInvCheck("CV: invHmMatrix 应全部成功");
	CLoopCheck cvInvPoseCheck("CV: invPose 应全部成功");

	double maxErr = 0.0;
	for (int i = 0; i < 500; ++i)
	{
		const S_POSE pose(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));

		const Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(pose);

		Eigen::Matrix4d egInv;
		const bool egOk = CTransformation_EG::invHmMatrix(egMatrix, egInv);
		egInvCheck.record(egOk, i);
		if (!egOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, (egInv * egMatrix - Eigen::Matrix4d::Identity()).norm());
		maxErr = std::max(maxErr, (egInv - egMatrix.inverse()).norm());

		// 位姿级求逆应与矩阵级一致
		S_POSE egInvPose;
		const bool egPoseOk = CTransformation_EG::invPose(pose, egInvPose);
		egInvPoseCheck.record(egPoseOk, i);
		if (!egPoseOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, (CTransformation_EG::pose2HmMatrix(egInvPose) - egInv).norm());

		// 逆两次回到原位姿
		S_POSE backPose;
		const bool backOk = CTransformation_EG::invPose(egInvPose, backPose);
		egInvPoseCheck.record(backOk, i);
		if (backOk)
		{
			maxErr = std::max(maxErr, maxAbsDiff(backPose, pose));
		}

		// OpenCV 侧
		const cv::Mat cvMatrix = CTransformation_CV::pose2HmMatrix(pose);
		cv::Mat cvInv;
		const bool cvOk = CTransformation_CV::invHmMatrix(cvMatrix, cvInv);
		cvInvCheck.record(cvOk, i);
		if (!cvOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, cv::norm(cvInv * cvMatrix - cv::Mat::eye(4, 4, CV_64F)));
		maxErr = std::max(maxErr, cv::norm(cvInv - eigenToCvMat4(egInv)));

		S_POSE cvInvPose;
		const bool cvPoseOk = CTransformation_CV::invPose(pose, cvInvPose);
		cvInvPoseCheck.record(cvPoseOk, i);
		if (cvPoseOk)
		{
			maxErr = std::max(maxErr, maxAbsDiff(cvInvPose, egInvPose));
		}
	}

	CHECK_LOOP(egInvCheck);
	CHECK_LOOP(egInvPoseCheck);
	CHECK_LOOP(cvInvCheck);
	CHECK_LOOP(cvInvPoseCheck);
	info("最大误差", maxErr);
	CHECK(maxErr < 1e-8);

	// 非法矩阵应被拒绝，且输出置为单位阵
	Eigen::Matrix4d badEg = Eigen::Matrix4d::Identity();
	badEg(3, 3) = 2.0;
	Eigen::Matrix4d outEg;
	CHECK(!CTransformation_EG::invHmMatrix(badEg, outEg));
	CHECK((outEg - Eigen::Matrix4d::Identity()).norm() == 0.0);

	cv::Mat badCv = cv::Mat::eye(4, 4, CV_64F);
	badCv.at<double>(3, 3) = 2.0;
	cv::Mat outCv;
	CHECK(!CTransformation_CV::invHmMatrix(badCv, outCv));
	CHECK(cv::norm(outCv - cv::Mat::eye(4, 4, CV_64F)) == 0.0);
}

// ===========================================================================
// C2：齐次矩阵复合 / 位姿复合
// ===========================================================================
static void test_compose()
{
	section("EG/CV: 齐次矩阵复合与位姿复合");

	CLoopCheck egComposeCheck("EG: composeHmMatrix 应全部成功");
	CLoopCheck egComposePoseCheck("EG: composePose / invPose 应全部成功");
	CLoopCheck cvComposeCheck("CV: composeHmMatrix 应全部成功");
	CLoopCheck cvComposePoseCheck("CV: composePose 应全部成功");

	double maxErr = 0.0;
	for (int i = 0; i < 300; ++i)
	{
		const S_POSE a(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));
		const S_POSE b(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));

		const Eigen::Matrix4d egA = CTransformation_EG::pose2HmMatrix(a);
		const Eigen::Matrix4d egB = CTransformation_EG::pose2HmMatrix(b);

		Eigen::Matrix4d egComposed;
		const bool egOk = CTransformation_EG::composeHmMatrix(egA, egB, egComposed);
		egComposeCheck.record(egOk, i);
		if (!egOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, (egComposed - egA * egB).norm());

		// 位姿级复合应与矩阵级复合一致
		S_POSE egComposedPose;
		const bool egPoseOk = CTransformation_EG::composePose(a, b, egComposedPose);
		egComposePoseCheck.record(egPoseOk, i);
		if (!egPoseOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, (CTransformation_EG::pose2HmMatrix(egComposedPose) - egComposed).norm());

		// a * a^-1 = I
		S_POSE aInv;
		const bool aInvOk = CTransformation_EG::invPose(a, aInv);
		egComposePoseCheck.record(aInvOk, i);
		if (aInvOk)
		{
			S_POSE identityPose;
			const bool identityOk = CTransformation_EG::composePose(a, aInv, identityPose);
			egComposePoseCheck.record(identityOk, i);
			if (identityOk)
			{
				maxErr = std::max(maxErr, (CTransformation_EG::pose2HmMatrix(identityPose) - Eigen::Matrix4d::Identity()).norm());
			}
		}

		// OpenCV 侧
		const cv::Mat cvA = CTransformation_CV::pose2HmMatrix(a);
		const cv::Mat cvB = CTransformation_CV::pose2HmMatrix(b);
		cv::Mat cvComposed;
		const bool cvOk = CTransformation_CV::composeHmMatrix(cvA, cvB, cvComposed);
		cvComposeCheck.record(cvOk, i);
		if (!cvOk)
		{
			continue;
		}

		maxErr = std::max(maxErr, cv::norm(cvComposed - eigenToCvMat4(egComposed)));

		S_POSE cvComposedPose;
		const bool cvPoseOk = CTransformation_CV::composePose(a, b, cvComposedPose);
		cvComposePoseCheck.record(cvPoseOk, i);
		if (cvPoseOk)
		{
			maxErr = std::max(maxErr, maxAbsDiff(cvComposedPose, egComposedPose));
		}
	}

	CHECK_LOOP(egComposeCheck);
	CHECK_LOOP(egComposePoseCheck);
	CHECK_LOOP(cvComposeCheck);
	CHECK_LOOP(cvComposePoseCheck);
	info("最大误差", maxErr);
	CHECK(maxErr < 1e-8);

	// 非法输入
	Eigen::Matrix4d badEg = Eigen::Matrix4d::Identity();
	badEg(3, 0) = 5.0;
	Eigen::Matrix4d outEg;
	CHECK(!CTransformation_EG::composeHmMatrix(badEg, Eigen::Matrix4d::Identity(), outEg));
	CHECK((outEg - Eigen::Matrix4d::Identity()).norm() == 0.0);

	cv::Mat badCv = cv::Mat::eye(4, 4, CV_64F);
	badCv.at<double>(3, 0) = 5.0;
	cv::Mat outCv;
	CHECK(!CTransformation_CV::composeHmMatrix(badCv, cv::Mat::eye(4, 4, CV_64F), outCv));
}

// ===========================================================================
// C3：位姿插值
// ===========================================================================
static void test_interpolate()
{
	section("EG/CV: 位姿插值");

	const S_POSE from(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
	const S_POSE to(100.0, 200.0, 300.0, 0.0, 0.0, 90.0);

	S_POSE out;
	CHECK(CTransformation_EG::interpolatePose(from, to, 0.0, out));
	CHECK(maxAbsDiff(out, from) < 1e-9);

	CHECK(CTransformation_EG::interpolatePose(from, to, 1.0, out));
	CHECK(maxAbsDiff(out, to) < 1e-9);

	// 中点：平移取中值，旋转取 45 度
	CHECK(CTransformation_EG::interpolatePose(from, to, 0.5, out));
	CHECK(std::abs(out.X - 50.0) < 1e-9);
	CHECK(std::abs(out.Y - 100.0) < 1e-9);
	CHECK(std::abs(out.Z - 150.0) < 1e-9);
	CHECK(std::abs(out.R3 - 45.0) < 1e-9);

	// 外插：t=2 应等于相对旋转叠加两次（旋转 180 度时欧拉角 ±180 等价，故用矩阵比较）
	CHECK(CTransformation_EG::interpolatePose(from, to, 2.0, out));
	const Eigen::Matrix3d expectedTwice = CTransformation_EG::rotDegree2Matrix(0.0, 0.0, 180.0);
	CHECK((CTransformation_EG::pose2HmMatrix(out).block<3, 3>(0, 0) - expectedTwice).norm() < 1e-9);
	CHECK(std::abs(out.X - 200.0) < 1e-9);

	// 随机一致性：与"相对旋转按比例缩放"的定义吻合，且 EG 与 CV 结果一致
	CLoopCheck egCheck("EG: interpolatePose 应全部成功");
	CLoopCheck cvCheck("CV: interpolatePose 应全部成功");

	double maxRotErr = 0.0;
	double maxPosErr = 0.0;
	double maxCrossErr = 0.0;
	int skipped = 0;

	for (int i = 0; i < 300; ++i)
	{
		const S_POSE a(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));
		const S_POSE b(uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0), uniform(-1000.0, 1000.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));
		const double t = uniform(0.0, 1.0);

		const Eigen::Matrix4d aMatrix = CTransformation_EG::pose2HmMatrix(a);
		const Eigen::Matrix4d bMatrix = CTransformation_EG::pose2HmMatrix(b);

		// 相对旋转恰为 pi 时轴向符号本身不唯一，两套实现的插值路径可能不同，跳过
		const Eigen::AngleAxisd relRot(aMatrix.block<3, 3>(0, 0).transpose() * bMatrix.block<3, 3>(0, 0));
		if (std::abs(relRot.angle() - M_PI) < 1e-4)
		{
			++skipped;
			continue;
		}

		const Eigen::Matrix3d expectedRot = aMatrix.block<3, 3>(0, 0)
			* Eigen::AngleAxisd(t * relRot.angle(), relRot.axis()).toRotationMatrix();
		const Eigen::Vector3d expectedPos = (1.0 - t) * aMatrix.block<3, 1>(0, 3) + t * bMatrix.block<3, 1>(0, 3);

		S_POSE egOut;
		const bool egOk = CTransformation_EG::interpolatePose(a, b, t, egOut);
		egCheck.record(egOk, i);
		if (!egOk)
		{
			continue;
		}

		const Eigen::Matrix4d egMatrix = CTransformation_EG::pose2HmMatrix(egOut);
		maxRotErr = std::max(maxRotErr, (egMatrix.block<3, 3>(0, 0) - expectedRot).norm());
		maxPosErr = std::max(maxPosErr, (egMatrix.block<3, 1>(0, 3) - expectedPos).norm());

		S_POSE cvOut;
		const bool cvOk = CTransformation_CV::interpolatePose(a, b, t, cvOut);
		cvCheck.record(cvOk, i);
		if (cvOk)
		{
			maxCrossErr = std::max(maxCrossErr, maxAbsDiff(cvOut, egOut));
		}
	}

	CHECK_LOOP(egCheck);
	CHECK_LOOP(cvCheck);
	info("相对期望旋转最大误差", maxRotErr);
	info("相对期望平移最大误差", maxPosErr);
	info("EG 与 CV 最大差异", maxCrossErr);
	CHECK(maxRotErr < 1e-8);
	CHECK(maxPosErr < 1e-8);
	CHECK(maxCrossErr < 1e-6);
	CHECK(skipped <= 3);
}

// ===========================================================================
// S_POSE 的比较与输出算子
// ===========================================================================
// ===========================================================================
// 原地调用：输出参数与输入是同一个对象
// ===========================================================================
// 回归：带输出参数的接口允许 out 与 in 是同一个对象（如 invPose(pose, pose)）。
// 曾经的实现进门先把出参置成单位阵 / 零位姿，原地调用时这行会在读取入参之前就把入参改掉：
// 求逆返回单位阵、复合返回第二个操作数、插值从零位姿出发 —— 结果全是合法值且返回 true。
static void test_in_place_calls()
{
	section("EG/CV: 原地调用（out 与 in 是同一个对象）");

	CLoopCheck egHmCheck("EG: 原地求逆 / 复合与分开写不一致");
	CLoopCheck cvHmCheck("CV: 原地求逆 / 复合与分开写不一致");
	CLoopCheck egPoseCheck("EG: 原地位姿求逆 / 复合 / 插值与分开写不一致");
	CLoopCheck cvPoseCheck("CV: 原地位姿求逆 / 复合 / 插值与分开写不一致");

	double maxErr = 0.0;
	for (int i = 0; i < 100; ++i)
	{
		const S_POSE pose(uniform(-500.0, 500.0), uniform(-500.0, 500.0), uniform(-500.0, 500.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));
		const S_POSE target(uniform(-500.0, 500.0), uniform(-500.0, 500.0), uniform(-500.0, 500.0),
			uniform(-180.0, 180.0), uniform(-80.0, 80.0), uniform(-180.0, 180.0));
		const double t = uniform(-0.5, 1.5);

		// ---------------- 齐次矩阵（Eigen） ----------------
		const Eigen::Matrix4d egA = CTransformation_EG::pose2HmMatrix(pose);
		const Eigen::Matrix4d egB = CTransformation_EG::pose2HmMatrix(target);

		Eigen::Matrix4d egIterRef;
		bool egOk = CTransformation_EG::invHmMatrix(egA, egIterRef);
		Eigen::Matrix4d egIterInPlace = egA;
		egOk = CTransformation_EG::invHmMatrix(egIterInPlace, egIterInPlace) && egOk;
		double egErr = (egIterRef - egIterInPlace).cwiseAbs().maxCoeff();

		// 复合：第一个操作数同时当输出，第二个操作数也试一次
		Eigen::Matrix4d egCompRef;
		egOk = CTransformation_EG::composeHmMatrix(egA, egB, egCompRef) && egOk;
		Eigen::Matrix4d egCompInA = egA;
		egOk = CTransformation_EG::composeHmMatrix(egCompInA, egB, egCompInA) && egOk;
		egErr = std::max(egErr, (egCompRef - egCompInA).cwiseAbs().maxCoeff());
		Eigen::Matrix4d egCompInB = egB;
		egOk = CTransformation_EG::composeHmMatrix(egA, egCompInB, egCompInB) && egOk;
		egErr = std::max(egErr, (egCompRef - egCompInB).cwiseAbs().maxCoeff());

		maxErr = std::max(maxErr, egErr);
		egHmCheck.record(egOk && egErr < 1e-12, i);

		// ---------------- 齐次矩阵（OpenCV） ----------------
		const cv::Mat cvA = CTransformation_CV::pose2HmMatrix(pose);
		const cv::Mat cvB = CTransformation_CV::pose2HmMatrix(target);

		cv::Mat cvIterRef;
		bool cvOk = CTransformation_CV::invHmMatrix(cvA, cvIterRef);
		cv::Mat cvIterInPlace = cvA.clone();
		cvOk = CTransformation_CV::invHmMatrix(cvIterInPlace, cvIterInPlace) && cvOk;
		double cvErr = cv::norm(cvIterRef - cvIterInPlace, cv::NORM_INF);

		cv::Mat cvCompRef;
		cvOk = CTransformation_CV::composeHmMatrix(cvA, cvB, cvCompRef) && cvOk;
		cv::Mat cvCompInA = cvA.clone();
		cvOk = CTransformation_CV::composeHmMatrix(cvCompInA, cvB, cvCompInA) && cvOk;
		cvErr = std::max(cvErr, cv::norm(cvCompRef - cvCompInA, cv::NORM_INF));
		cv::Mat cvCompInB = cvB.clone();
		cvOk = CTransformation_CV::composeHmMatrix(cvA, cvCompInB, cvCompInB) && cvOk;
		cvErr = std::max(cvErr, cv::norm(cvCompRef - cvCompInB, cv::NORM_INF));

		maxErr = std::max(maxErr, cvErr);
		cvHmCheck.record(cvOk && cvErr < 1e-12, i);

		// ---------------- 位姿（Eigen） ----------------
		S_POSE egPoseRef;
		bool egPoseOk = CTransformation_EG::invPose(pose, egPoseRef);
		S_POSE egInPlace = pose;
		egPoseOk = CTransformation_EG::invPose(egInPlace, egInPlace) && egPoseOk;
		double egPoseErr = maxAbsDiff(egPoseRef, egInPlace);

		S_POSE egCompPoseRef;
		egPoseOk = CTransformation_EG::composePose(pose, target, egCompPoseRef) && egPoseOk;
		S_POSE egPoseCompInA = pose;
		egPoseOk = CTransformation_EG::composePose(egPoseCompInA, target, egPoseCompInA) && egPoseOk;
		egPoseErr = std::max(egPoseErr, maxAbsDiff(egCompPoseRef, egPoseCompInA));
		S_POSE egPoseCompInB = target;
		egPoseOk = CTransformation_EG::composePose(pose, egPoseCompInB, egPoseCompInB) && egPoseOk;
		egPoseErr = std::max(egPoseErr, maxAbsDiff(egCompPoseRef, egPoseCompInB));

		S_POSE egInterpRef;
		egPoseOk = CTransformation_EG::interpolatePose(pose, target, t, egInterpRef) && egPoseOk;
		S_POSE egInterpInFrom = pose;
		egPoseOk = CTransformation_EG::interpolatePose(egInterpInFrom, target, t, egInterpInFrom) && egPoseOk;
		egPoseErr = std::max(egPoseErr, maxAbsDiff(egInterpRef, egInterpInFrom));
		S_POSE egInterpInTo = target;
		egPoseOk = CTransformation_EG::interpolatePose(pose, egInterpInTo, t, egInterpInTo) && egPoseOk;
		egPoseErr = std::max(egPoseErr, maxAbsDiff(egInterpRef, egInterpInTo));

		maxErr = std::max(maxErr, egPoseErr);
		egPoseCheck.record(egPoseOk && egPoseErr < 1e-9, i);

		// ---------------- 位姿（OpenCV） ----------------
		S_POSE cvPoseRef;
		bool cvPoseOk = CTransformation_CV::invPose(pose, cvPoseRef);
		S_POSE cvInPlace = pose;
		cvPoseOk = CTransformation_CV::invPose(cvInPlace, cvInPlace) && cvPoseOk;
		double cvPoseErr = maxAbsDiff(cvPoseRef, cvInPlace);

		S_POSE cvCompPoseRef;
		cvPoseOk = CTransformation_CV::composePose(pose, target, cvCompPoseRef) && cvPoseOk;
		S_POSE cvPoseCompInA = pose;
		cvPoseOk = CTransformation_CV::composePose(cvPoseCompInA, target, cvPoseCompInA) && cvPoseOk;
		cvPoseErr = std::max(cvPoseErr, maxAbsDiff(cvCompPoseRef, cvPoseCompInA));
		S_POSE cvPoseCompInB = target;
		cvPoseOk = CTransformation_CV::composePose(pose, cvPoseCompInB, cvPoseCompInB) && cvPoseOk;
		cvPoseErr = std::max(cvPoseErr, maxAbsDiff(cvCompPoseRef, cvPoseCompInB));

		S_POSE cvInterpRef;
		cvPoseOk = CTransformation_CV::interpolatePose(pose, target, t, cvInterpRef) && cvPoseOk;
		S_POSE cvInterpInFrom = pose;
		cvPoseOk = CTransformation_CV::interpolatePose(cvInterpInFrom, target, t, cvInterpInFrom) && cvPoseOk;
		cvPoseErr = std::max(cvPoseErr, maxAbsDiff(cvInterpRef, cvInterpInFrom));
		S_POSE cvInterpInTo = target;
		cvPoseOk = CTransformation_CV::interpolatePose(pose, cvInterpInTo, t, cvInterpInTo) && cvPoseOk;
		cvPoseErr = std::max(cvPoseErr, maxAbsDiff(cvInterpRef, cvInterpInTo));

		maxErr = std::max(maxErr, cvPoseErr);
		cvPoseCheck.record(cvPoseOk && cvPoseErr < 1e-9, i);
	}

	CHECK_LOOP(egHmCheck);
	CHECK_LOOP(cvHmCheck);
	CHECK_LOOP(egPoseCheck);
	CHECK_LOOP(cvPoseCheck);

	info("原地调用与分开写的最大差异", maxErr);

	// 失败语义不变：非法输入 + 原地调用时，输出仍被置为单位阵
	{
		Eigen::Matrix4d egBad = Eigen::Matrix4d::Identity();
		egBad(0, 0) = 2.0;					// 旋转块不再正交
		CHECK(!CTransformation_EG::invHmMatrix(egBad, egBad));
		CHECK((egBad - Eigen::Matrix4d::Identity()).cwiseAbs().maxCoeff() == 0.0);

		cv::Mat cvBad = cv::Mat::eye(4, 4, CV_64F);
		cvBad.at<double>(0, 0) = 2.0;
		CHECK(!CTransformation_CV::invHmMatrix(cvBad, cvBad));
		CHECK(cv::norm(cvBad - cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF) == 0.0);
	}
}
static void test_pose_operators()
{
	section("S_POSE: 比较与输出算子");

	const S_POSE a(1.0, 2.0, 3.0, 10.0, 20.0, 30.0);
	const S_POSE b(1.0, 2.0, 3.0, 10.0, 20.0, 30.0);
	S_POSE c = a;

	CHECK(a == b);
	CHECK(!(a != b));
	CHECK(a == c);

	// 逐分量精确比较：极小的差异也应判定为不相等
	c.R3 += 1e-9;
	CHECK(a != c);
	CHECK(!(a == c));

	// 默认构造的位姿应与全零位姿相等
	CHECK(S_POSE() == S_POSE(0.0, 0.0, 0.0, 0.0, 0.0, 0.0));

	// 输出算子：格式固定为 [X, Y, Z | Rx, Ry, Rz]
	std::ostringstream stream;
	stream << a;
	CHECK(stream.str() == "[1, 2, 3 | 10, 20, 30]");
}

// ===========================================================================
// 12 种旋转序列
// ===========================================================================
static void test_all_rotation_sequences()
{
	section("EG/CV: 24 种旋转序列（固定角 12 + 欧拉角 12）");

	// 轴顺序与类型在此硬编码，用于交叉验证 common.h 里的查询辅助
	struct S_SEQUENCE_CASE
	{
		int BareIndex;			// 0..11，对应固定角与欧拉角两组里同名的那一项
		const char* Name;
		int Axis[3];
		bool TaitBryan;
	};

	const S_SEQUENCE_CASE cases[] =
	{
		{ 0,  "XYZ", { 0, 1, 2 }, true },
		{ 1,  "XZY", { 0, 2, 1 }, true },
		{ 2,  "YXZ", { 1, 0, 2 }, true },
		{ 3,  "YZX", { 1, 2, 0 }, true },
		{ 4,  "ZXY", { 2, 0, 1 }, true },
		{ 5,  "ZYX", { 2, 1, 0 }, true },
		{ 6,  "XYX", { 0, 1, 0 }, false },
		{ 7,  "XZX", { 0, 2, 0 }, false },
		{ 8,  "YXY", { 1, 0, 1 }, false },
		{ 9,  "YZY", { 1, 2, 1 }, false },
		{ 10, "ZXZ", { 2, 0, 2 }, false },
		{ 11, "ZYZ", { 2, 1, 2 }, false }
	};

	double maxForwardErr = 0.0;
	double maxRoundErr = 0.0;
	double maxParityErr = 0.0;
	double maxGimbalErr = 0.0;
	double maxEquivalenceErr = 0.0;

	for (int frame = 0; frame < 2; ++frame)
	{
		const bool eulerFrame = (frame == 1);

		for (const S_SEQUENCE_CASE& item : cases)
		{
			const E_ROTATION_SEQUENCE rotSeq = static_cast<E_ROTATION_SEQUENCE>(
				eulerFrame ? item.BareIndex + ROTATION_SEQUENCE_COUNT : item.BareIndex);
			const std::string seqName = std::string(rotationSequenceFrameName(rotSeq)) + " " + item.Name;

			// ---- 查询辅助与枚举定义一致 ----
			int firstAxis = -1, secondAxis = -1, thirdAxis = -1;
			rotationSequenceAxes(rotSeq, firstAxis, secondAxis, thirdAxis);
			CHECK(firstAxis == item.Axis[0] && secondAxis == item.Axis[1] && thirdAxis == item.Axis[2]);
			CHECK(std::string(rotationSequenceName(rotSeq)) == item.Name);
			CHECK(isTaitBryanSequence(rotSeq) == item.TaitBryan);
			CHECK(isEulerRotationSequence(rotSeq) == eulerFrame);
			CHECK(isEulerRotationSequence(equivalentFixedSequence(rotSeq)) == false);

			CLoopCheck roundCheck("往返失败，" + seqName);
			CLoopCheck parityCheck("EG 与 CV 结果不一致，" + seqName);

			for (int i = 0; i < 300; ++i)
			{
				const double theta1 = uniform(-180.0, 180.0);
				const double theta3 = uniform(-180.0, 180.0);
				// 避开万向锁：Tait-Bryan 在 theta2 = ±90 度，Proper Euler 在 theta2 = 0 / 180 度
				const double theta2 = item.TaitBryan ? uniform(-85.0, 85.0) : uniform(5.0, 175.0);

				// 1) 正向：与独立写法对比（固定角左乘、欧拉角右乘，绕过库内实现）
				const double angles[3] = { theta1, theta2, theta3 };
				Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
				for (int k = 0; k < 3; ++k)
				{
					Eigen::Vector3d axis = Eigen::Vector3d::Zero();
					axis[item.Axis[k]] = 1.0;
					const Eigen::Matrix3d single = Eigen::AngleAxisd(CTransformation_EG::degree2Radian(angles[k]), axis).toRotationMatrix();
					expected = eulerFrame ? (expected * single) : (single * expected);
				}

				const Eigen::Matrix3d egMatrix = CTransformation_EG::rotDegree2Matrix(theta1, theta2, theta3, rotSeq);
				maxForwardErr = std::max(maxForwardErr, (egMatrix - expected).norm());

				// 2) 往返：解回角度后重建矩阵
				Eigen::Vector3d egAngles;
				const bool roundOk = CTransformation_EG::rotMatrix2RotDegree(egMatrix, rotSeq, egAngles);
				roundCheck.record(roundOk, i);
				if (roundOk)
				{
					const Eigen::Matrix3d rebuild = CTransformation_EG::rotDegree2Matrix(egAngles[0], egAngles[1], egAngles[2], rotSeq);
					maxRoundErr = std::max(maxRoundErr, (rebuild - egMatrix).norm());
				}

				// 3) EG 与 CV 一致
				const cv::Mat cvMatrix = CTransformation_CV::rotDegree2Matrix(theta1, theta2, theta3, rotSeq);
				maxParityErr = std::max(maxParityErr, cv::norm(cvMatrix - eigenToCvMat3(egMatrix)));

				cv::Vec3d cvAngles;
				const bool cvOk = CTransformation_CV::rotMatrix2RotDegree(cvMatrix, rotSeq, cvAngles);
				parityCheck.record(cvOk, i);
				if (cvOk)
				{
					const cv::Mat cvRebuild = CTransformation_CV::rotDegree2Matrix(cvAngles[0], cvAngles[1], cvAngles[2], rotSeq);
					maxParityErr = std::max(maxParityErr, cv::norm(cvRebuild - cvMatrix));
				}

				// 4) 欧拉角与固定角的等价关系：EULER_ABC(t1,t2,t3) == FIX_CBA(t3,t2,t1)
				if (eulerFrame)
				{
					const Eigen::Matrix3d asFixed = CTransformation_EG::rotDegree2Matrix(theta3, theta2, theta1, equivalentFixedSequence(rotSeq));
					maxEquivalenceErr = std::max(maxEquivalenceErr, (egMatrix - asFixed).norm());
				}
			}

			CHECK_LOOP(roundCheck);
			CHECK_LOOP(parityCheck);

			// ---- 万向锁：只要求矩阵可重建 ----
			const double gimbalValues[2] = { item.TaitBryan ? 90.0 : 0.0, item.TaitBryan ? -90.0 : 180.0 };
			for (int g = 0; g < 2; ++g)
			{
				CLoopCheck gimbalCheck("万向锁（theta2 = " + std::to_string(gimbalValues[g]) + " 度）失败，" + seqName);

				for (int i = 0; i < 100; ++i)
				{
					const double theta1 = uniform(-180.0, 180.0);
					const double theta3 = uniform(-180.0, 180.0);
					const Eigen::Matrix3d rotMatrix = CTransformation_EG::rotDegree2Matrix(theta1, gimbalValues[g], theta3, rotSeq);

					Eigen::Vector3d angles;
					const bool ok = CTransformation_EG::rotMatrix2RotDegree(rotMatrix, rotSeq, angles);
					gimbalCheck.record(ok, i);
					if (ok)
					{
						const Eigen::Matrix3d rebuild = CTransformation_EG::rotDegree2Matrix(angles[0], angles[1], angles[2], rotSeq);
						maxGimbalErr = std::max(maxGimbalErr, (rebuild - rotMatrix).norm());
					}
				}

				CHECK_LOOP(gimbalCheck);
			}
		}
	}

	info("正向对独立实现最大误差", maxForwardErr);
	info("往返重建最大误差", maxRoundErr);
	info("EG 与 CV 最大差异", maxParityErr);
	info("万向锁重建最大误差", maxGimbalErr);
	info("欧拉角与固定角等价性最大差异", maxEquivalenceErr);
	CHECK(maxForwardErr < 1e-12);
	CHECK(maxRoundErr < 1e-9);
	CHECK(maxParityErr < 1e-9);
	CHECK(maxGimbalErr < 1e-9);
	CHECK(maxEquivalenceErr < 1e-12);
}
// ===========================================================================
int main()
{
	std::cout << std::setprecision(6) << std::boolalpha;
	std::cout << "================ 位姿变换回归测试 ================" << std::endl;

	test_tolerance_constants();
	test_pose_operators();

	test_eg_angle_unit();
	test_eg_euler_roundtrip(E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ, "EG: XYZ 欧拉角往返");
	test_eg_euler_roundtrip(E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX, "EG: ZYX 欧拉角往返");
	test_eg_gimbal_lock();
	test_eg_pose_roundtrip();
	test_eg_rodrigues_roundtrip();
	test_eg_rodrigues_near_pi();
	test_eg_small_angle();
	test_eg_nan_vanish();
	test_eg_invalid_input();
	test_eg_rodrigues_pose_angle_type();

	test_cv_euler_roundtrip();
	test_cv_gimbal_lock();
	test_cv_inverse_keeps_input();
	test_cv_pose_roundtrip();
	test_cv_rodrigues_input_types();
	test_cv_rodrigues_roundtrip();
	test_cv_rodrigues_pose_angle_type();

	test_eg_cv_consistency();
	test_all_rotation_sequences();

	test_euler_validation();
	test_hm_matrix_validation();
	test_near_pi_axis_sign();
	test_inverse();
	test_compose();
	test_interpolate();
	test_in_place_calls();

	std::cout << std::endl << "================ 测试结果 ================" << std::endl;
	std::cout << "  断言组数: " << g_checked << " 组" << std::endl;
	std::cout << "  循环内迭代校验: " << g_iterations << " 次" << std::endl;
	std::cout << "  失败个数: " << g_failed << std::endl;

	if (g_failed == 0)
	{
		std::cout << "  结论: 全部通过" << std::endl;
	}
	else
	{
		std::cout << "  结论: 存在失败用例" << std::endl;
	}

	return g_failed;
}
