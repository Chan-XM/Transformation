#ifndef COMMON_H
#define COMMON_H

#include <cmath>
#include <ostream>

// 圆周率：用字面量而不是 std::acos(-1)。
// 好处是可用于常量表达式，也不必依赖 <cmath> 里一定出现 std::acos；
// 标准库并不保证无条件提供 M_PI，故保留 #ifndef 保护以兼容已有的定义。
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif // !M_PI

/// <summary>
/// 角度与弧度的换算系数
/// 唯一定义处：避免各处重复书写 180 / M_PI
/// </summary>
namespace TRANSFORM_CONST
{
	/// 每度对应的弧度数（度 -> 弧度）
	constexpr double RAD_PER_DEG = M_PI / 180.0;

	/// 每弧度对应的度数（弧度 -> 度）
	constexpr double DEG_PER_RAD = 180.0 / M_PI;
}

/// <summary>
/// 旋转序列（固定角坐标系下依次绕哪三个轴旋转）
/// 角度一律按「顺序位置」解释：theta1 绕序列第 1 个轴、theta2 绕第 2 个轴、theta3 绕第 3 个轴，
/// 且三个旋转都绕固定坐标系中的轴进行，因此 R = Rc(theta3) * Rb(theta2) * Ra(theta1)。
///
/// 共 12 种，分两类：
/// - Tait-Bryan（前 6 个）：三个轴互不相同，等价于反序的内旋欧拉角（如 XYZ 等价于 Z-Y-X 欧拉角）
/// - Proper Euler（后 6 个）：首尾同轴（如 XYX 中的 X 要转两次），此时 theta1 与 theta3 都绕同一个轴
/// </summary>
enum class E_ROTATION_SEQUENCE
{
	// ---- Tait-Bryan：三轴互不相同 ----
	E_SEQ_XYZ = 0,
	E_SEQ_XZY = 1,
	E_SEQ_YXZ = 2,
	E_SEQ_YZX = 3,
	E_SEQ_ZXY = 4,
	E_SEQ_ZYX = 5,

	// ---- Proper Euler：首尾同轴 ----
	E_SEQ_XYX = 6,
	E_SEQ_XZX = 7,
	E_SEQ_YXY = 8,
	E_SEQ_YZY = 9,
	E_SEQ_ZXZ = 10,
	E_SEQ_ZYZ = 11
};

/// <summary>
/// 取得旋转序列的三个轴（0 = X，1 = Y，2 = Z），顺序即旋转作用的顺序
/// </summary>
inline void rotationSequenceAxes(E_ROTATION_SEQUENCE rotSeq, int& firstAxis, int& secondAxis, int& thirdAxis)
{
	switch (rotSeq)
	{
	case E_ROTATION_SEQUENCE::E_SEQ_XYZ: firstAxis = 0; secondAxis = 1; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_XZY: firstAxis = 0; secondAxis = 2; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_YXZ: firstAxis = 1; secondAxis = 0; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_YZX: firstAxis = 1; secondAxis = 2; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_ZXY: firstAxis = 2; secondAxis = 0; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_ZYX: firstAxis = 2; secondAxis = 1; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_XYX: firstAxis = 0; secondAxis = 1; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_XZX: firstAxis = 0; secondAxis = 2; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_YXY: firstAxis = 1; secondAxis = 0; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_YZY: firstAxis = 1; secondAxis = 2; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_ZXZ: firstAxis = 2; secondAxis = 0; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_ZYZ: firstAxis = 2; secondAxis = 1; thirdAxis = 2; return;
	default: firstAxis = 0; secondAxis = 1; thirdAxis = 2; return;
	}
}

/// <summary>
/// 旋转序列名称（如 "XYZ"），便于日志与测试输出
/// </summary>
inline const char* rotationSequenceName(E_ROTATION_SEQUENCE rotSeq)
{
	switch (rotSeq)
	{
	case E_ROTATION_SEQUENCE::E_SEQ_XYZ: return "XYZ";
	case E_ROTATION_SEQUENCE::E_SEQ_XZY: return "XZY";
	case E_ROTATION_SEQUENCE::E_SEQ_YXZ: return "YXZ";
	case E_ROTATION_SEQUENCE::E_SEQ_YZX: return "YZX";
	case E_ROTATION_SEQUENCE::E_SEQ_ZXY: return "ZXY";
	case E_ROTATION_SEQUENCE::E_SEQ_ZYX: return "ZYX";
	case E_ROTATION_SEQUENCE::E_SEQ_XYX: return "XYX";
	case E_ROTATION_SEQUENCE::E_SEQ_XZX: return "XZX";
	case E_ROTATION_SEQUENCE::E_SEQ_YXY: return "YXY";
	case E_ROTATION_SEQUENCE::E_SEQ_YZY: return "YZY";
	case E_ROTATION_SEQUENCE::E_SEQ_ZXZ: return "ZXZ";
	case E_ROTATION_SEQUENCE::E_SEQ_ZYZ: return "ZYZ";
	default: return "Unknown";
	}
}

/// <summary>
/// 是否为 Tait-Bryan 序列（三个轴互不相同）；否则为首尾同轴的 Proper Euler 序列
/// </summary>
inline bool isTaitBryanSequence(E_ROTATION_SEQUENCE rotSeq)
{
	int firstAxis = 0, secondAxis = 0, thirdAxis = 0;
	rotationSequenceAxes(rotSeq, firstAxis, secondAxis, thirdAxis);
	return firstAxis != thirdAxis;
}

/// <summary>
/// 旋转角角度单位类型（degree/radian）
/// </summary>
enum class E_ANGLE_TYPE
{
	E_TYPE_DEGREE = 0,
	E_TYPE_RADIAN = 1
};

/// <summary>
/// 数值容差常量
/// 把「输入合法性校验容差」与「算法分支阈值」分开命名，避免同一个数字承担两种语义
/// </summary>
namespace TRANSFORM_TOL
{
	/// 输入合法性校验：旋转矩阵正交性 / 行列式的允许偏差（容忍 float 精度与标定误差）
	constexpr double CHECK_ORTHOGONAL = 1e-6;

	/// 数值分支：旋转向量模长小于该值时视为零旋转（只与 double 精度有关）
	constexpr double BRANCH_ZERO_ANGLE = 1e-12;

	/// 数值分支：旋转角与 pi 的差值小于该值时视为恰好 pi
	constexpr double BRANCH_NEAR_PI = 1e-6;

	/// 数值分支：从 R + I 提取旋转轴时，判定某列可用的最小范数
	constexpr double BRANCH_AXIS_ELEMENT = 1e-6;

	/// 数值分支：欧拉角解算中万向锁判定（与 pi/2 的允许差值，弧度）
	constexpr double BRANCH_GIMBAL_LOCK = 1e-6;
}

/// <summary>
/// 位姿结构体
/// </summary>
struct S_POSE
{
public:
	explicit S_POSE(double x, double y, double z, double rx, double ry, double rz)
		:X(x), Y(y), Z(z), Rx(rx), Ry(ry), Rz(rz) {};

	/// 默认构造：分量全部置零，便于作为输出参数使用
	S_POSE() : X(0.0), Y(0.0), Z(0.0), Rx(0.0), Ry(0.0), Rz(0.0) {}
public:
	double X;	double Y;	double Z;
	/// 三个旋转分量：依次对应 rotSeq 第 1/2/3 个轴的转角
	/// 默认序列 XYZ 时即绕 X / Y / Z 轴的转角；换成其它序列时含义随序列改变
	double Rx;	double Ry;	double Rz;
};
/// <summary>
/// 位姿相等：逐分量比较
/// 注意：这里是浮点精确比较，不引入容差；需要容差请调用方自行比较
/// </summary>
inline bool operator==(const S_POSE& lhs, const S_POSE& rhs)
{
	return lhs.X == rhs.X && lhs.Y == rhs.Y && lhs.Z == rhs.Z
		&& lhs.Rx == rhs.Rx && lhs.Ry == rhs.Ry && lhs.Rz == rhs.Rz;
}

/// <summary>
/// 位姿不等
/// </summary>
inline bool operator!=(const S_POSE& lhs, const S_POSE& rhs)
{
	return !(lhs == rhs);
}

/// <summary>
/// 位姿输出，格式为 [X, Y, Z | Rx, Ry, Rz]，便于日志与断言输出
/// </summary>
inline std::ostream& operator<<(std::ostream& out, const S_POSE& pose)
{
	out << "[" << pose.X << ", " << pose.Y << ", " << pose.Z
		<< " | " << pose.Rx << ", " << pose.Ry << ", " << pose.Rz << "]";
	return out;
}

#endif // !COMMON_H
