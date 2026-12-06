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
/// 旋转序列（依次绕哪三个轴旋转）
/// 角度一律按「顺序位置」解释：theta1 绕第 1 个轴、theta2 绕第 2 个轴、theta3 绕第 3 个轴。
///
/// 每种轴顺序有两种参考系：
/// - E_SEQ_FIX_***  ：固定角（外旋），三个旋转都绕固定坐标系的轴，
///                    因此 R = Rc(theta3) * Rb(theta2) * Ra(theta1)
/// - E_SEQ_EULER_***：欧拉角（内旋），三个旋转都绕自身（动）坐标系的轴，
///                    因此 R = Ra(theta1) * Rb(theta2) * Rc(theta3)
///
/// 两者一一对应：欧拉角 ABC 等价于固定角 CBA，且角度顺序相反，即
///     E_SEQ_EULER_ABC(t1, t2, t3) == E_SEQ_FIX_CBA(t3, t2, t1)
/// 例如 Z-Y-X 欧拉角与 X-Y-Z 固定角完全等价。实现上正是利用这一点：
/// 欧拉角只需把序列与角度同时反过来，即可完整复用固定角的公式。
///
/// 每类各 12 种，轴顺序分两族：
/// - Tait-Bryan（前 6 个）：三个轴互不相同
/// - Proper Euler（后 6 个）：首尾同轴（如 XYX 中的 X 要转两次），theta1 与 theta3 绕同一个轴
/// </summary>
enum class E_ROTATION_SEQUENCE
{
	// ---- 固定角（外旋）----
	// Tait-Bryan：三轴互不相同
	E_SEQ_FIX_XYZ = 0,
	E_SEQ_FIX_XZY = 1,
	E_SEQ_FIX_YXZ = 2,
	E_SEQ_FIX_YZX = 3,
	E_SEQ_FIX_ZXY = 4,
	E_SEQ_FIX_ZYX = 5,
	// Proper Euler：首尾同轴
	E_SEQ_FIX_XYX = 6,
	E_SEQ_FIX_XZX = 7,
	E_SEQ_FIX_YXY = 8,
	E_SEQ_FIX_YZY = 9,
	E_SEQ_FIX_ZXZ = 10,
	E_SEQ_FIX_ZYZ = 11,

	// ---- 欧拉角（内旋）----
	// 顺序必须与上面的固定角序列严格一一对应（取值 = 对应固定角序列 + ROTATION_SEQUENCE_COUNT）
	E_SEQ_EULER_XYZ = 12,
	E_SEQ_EULER_XZY = 13,
	E_SEQ_EULER_YXZ = 14,
	E_SEQ_EULER_YZX = 15,
	E_SEQ_EULER_ZXY = 16,
	E_SEQ_EULER_ZYX = 17,
	E_SEQ_EULER_XYX = 18,
	E_SEQ_EULER_XZX = 19,
	E_SEQ_EULER_YXY = 20,
	E_SEQ_EULER_YZY = 21,
	E_SEQ_EULER_ZXZ = 22,
	E_SEQ_EULER_ZYZ = 23
};

/// 每类（固定角 / 欧拉角）包含的序列个数
constexpr int ROTATION_SEQUENCE_COUNT = 12;

// 下面的辅助函数依赖「固定角块在 0..11、欧拉角块紧邻其后、两块顺序一一对应」这一布局，
// 用 static_assert 把它钉住，避免将来调整枚举顺序时这些辅助静默失效
static_assert(static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ) == 0,
	"固定角序列必须从 0 开始");
static_assert(static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ) == ROTATION_SEQUENCE_COUNT - 1,
	"固定角序列必须连续占据前 ROTATION_SEQUENCE_COUNT 个取值");
static_assert(static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_EULER_XYZ) == ROTATION_SEQUENCE_COUNT,
	"欧拉角序列必须紧接在固定角序列之后");
static_assert(static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_EULER_ZYZ) == 2 * ROTATION_SEQUENCE_COUNT - 1,
	"欧拉角序列必须以第 2 * ROTATION_SEQUENCE_COUNT 个取值结束");
static_assert(static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_EULER_ZYX)
		- static_cast<int>(E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX) == ROTATION_SEQUENCE_COUNT,
	"两个块的顺序必须一一对应：同名序列的取值相差 ROTATION_SEQUENCE_COUNT");

/// <summary>
/// 是否为欧拉角（内旋）序列
/// </summary>
inline bool isEulerRotationSequence(E_ROTATION_SEQUENCE rotSeq)
{
	return static_cast<int>(rotSeq) >= ROTATION_SEQUENCE_COUNT;
}

/// <summary>
/// 取同名的固定角序列（对固定角序列返回自身）
/// </summary>
inline E_ROTATION_SEQUENCE rotationSequenceFixedForm(E_ROTATION_SEQUENCE rotSeq)
{
	return static_cast<E_ROTATION_SEQUENCE>(static_cast<int>(rotSeq) % ROTATION_SEQUENCE_COUNT);
}

/// <summary>
/// 取同名的欧拉角序列
/// </summary>
inline E_ROTATION_SEQUENCE rotationSequenceEulerForm(E_ROTATION_SEQUENCE rotSeq)
{
	return static_cast<E_ROTATION_SEQUENCE>(
		static_cast<int>(rotSeq) % ROTATION_SEQUENCE_COUNT + ROTATION_SEQUENCE_COUNT);
}

/// <summary>
/// 取得旋转序列的三个轴（0 = X，1 = Y，2 = Z），顺序即旋转作用的顺序
/// 固定角与欧拉角共用同一张表：E_SEQ_EULER_XYZ 的轴同样是 X、Y、Z，
/// 区别只在于是绕固定轴还是绕自身轴
/// </summary>
inline void rotationSequenceAxes(E_ROTATION_SEQUENCE rotSeq, int& firstAxis, int& secondAxis, int& thirdAxis)
{
	switch (rotationSequenceFixedForm(rotSeq))
	{
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ: firstAxis = 0; secondAxis = 1; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZY: firstAxis = 0; secondAxis = 2; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXZ: firstAxis = 1; secondAxis = 0; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZX: firstAxis = 1; secondAxis = 2; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXY: firstAxis = 2; secondAxis = 0; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX: firstAxis = 2; secondAxis = 1; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYX: firstAxis = 0; secondAxis = 1; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZX: firstAxis = 0; secondAxis = 2; thirdAxis = 0; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXY: firstAxis = 1; secondAxis = 0; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZY: firstAxis = 1; secondAxis = 2; thirdAxis = 1; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ: firstAxis = 2; secondAxis = 0; thirdAxis = 2; return;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ: firstAxis = 2; secondAxis = 1; thirdAxis = 2; return;
	default: firstAxis = 0; secondAxis = 1; thirdAxis = 2; return;
	}
}

/// <summary>
/// 旋转序列名称（轴顺序，如 "XYZ"），便于日志与测试输出
/// </summary>
inline const char* rotationSequenceName(E_ROTATION_SEQUENCE rotSeq)
{
	switch (rotationSequenceFixedForm(rotSeq))
	{
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ: return "XYZ";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZY: return "XZY";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXZ: return "YXZ";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZX: return "YZX";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXY: return "ZXY";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX: return "ZYX";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYX: return "XYX";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZX: return "XZX";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXY: return "YXY";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZY: return "YZY";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ: return "ZXZ";
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ: return "ZYZ";
	default: return "Unknown";
	}
}

/// <summary>
/// 参考系名称："FIX"（固定角 / 外旋）或 "EULER"（欧拉角 / 内旋）
/// </summary>
inline const char* rotationSequenceFrameName(E_ROTATION_SEQUENCE rotSeq)
{
	return isEulerRotationSequence(rotSeq) ? "EULER" : "FIX";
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
/// 反转三个轴的顺序（如 XYZ -> ZYX、XZY -> YZX；XYX 这类回文序列反转后不变）
/// </summary>
inline E_ROTATION_SEQUENCE reversedFixedSequence(E_ROTATION_SEQUENCE rotSeq)
{
	switch (rotationSequenceFixedForm(rotSeq))
	{
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ: return E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZY: return E_ROTATION_SEQUENCE::E_SEQ_FIX_YZX;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXZ: return E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXY;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZX: return E_ROTATION_SEQUENCE::E_SEQ_FIX_XZY;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXY: return E_ROTATION_SEQUENCE::E_SEQ_FIX_YXZ;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYX: return E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XYX: return E_ROTATION_SEQUENCE::E_SEQ_FIX_XYX;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_XZX: return E_ROTATION_SEQUENCE::E_SEQ_FIX_XZX;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YXY: return E_ROTATION_SEQUENCE::E_SEQ_FIX_YXY;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_YZY: return E_ROTATION_SEQUENCE::E_SEQ_FIX_YZY;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ: return E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ;
	case E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ: return E_ROTATION_SEQUENCE::E_SEQ_FIX_ZYZ;
	default: return E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ;
	}
}

/// <summary>
/// 与给定序列等价的固定角序列：固定角返回自身；欧拉角 ABC 等价于固定角 CBA
/// 底层实现正是靠它复用固定角公式：EULER_ABC(t1, t2, t3) == FIX_CBA(t3, t2, t1)
/// </summary>
inline E_ROTATION_SEQUENCE equivalentFixedSequence(E_ROTATION_SEQUENCE rotSeq)
{
	return isEulerRotationSequence(rotSeq)
		? reversedFixedSequence(rotationSequenceFixedForm(rotSeq))
		: rotationSequenceFixedForm(rotSeq);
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
	explicit S_POSE(double x, double y, double z, double r1, double r2, double r3)
		:X(x), Y(y), Z(z), R1(r1), R2(r2), R3(r3) {};

	/// 默认构造：分量全部置零，便于作为输出参数使用
	S_POSE() : X(0.0), Y(0.0), Z(0.0), R1(0.0), R2(0.0), R3(0.0) {}
public:
	double X;	double Y;	double Z;

	/// 三个旋转分量：R1 / R2 / R3 依次是绕 rotSeq 第 1 / 2 / 3 个轴的转角，
	/// 与各接口的 theta1 / theta2 / theta3 一一对应
	/// （默认序列 E_SEQ_FIX_XYZ 时即绕 X / Y / Z 轴）。
	/// 注意：它们不是「绕 X / Y / Z 的角」——序列一变，同一个字段对应的轴就变了
	double R1;	double R2;	double R3;
};

/// <summary>
/// 位姿相等：逐分量比较
/// 注意：这里是浮点精确比较，不引入容差；需要容差请调用方自行比较
/// </summary>
inline bool operator==(const S_POSE& lhs, const S_POSE& rhs)
{
	return lhs.X == rhs.X && lhs.Y == rhs.Y && lhs.Z == rhs.Z
		&& lhs.R1 == rhs.R1 && lhs.R2 == rhs.R2 && lhs.R3 == rhs.R3;
}

/// <summary>
/// 位姿不等
/// </summary>
inline bool operator!=(const S_POSE& lhs, const S_POSE& rhs)
{
	return !(lhs == rhs);
}

/// <summary>
/// 位姿输出，格式为 [X, Y, Z | R1, R2, R3]，便于日志与断言输出
/// </summary>
inline std::ostream& operator<<(std::ostream& out, const S_POSE& pose)
{
	out << "[" << pose.X << ", " << pose.Y << ", " << pose.Z
		<< " | " << pose.R1 << ", " << pose.R2 << ", " << pose.R3 << "]";
	return out;
}

#endif // !COMMON_H
