/*****************************************************************************
*  @file     transformation_cv.cpp                                           *
*  @brief    用OpenCV实现三维空间中位姿与矩阵之间的变换                          *
*                                                                            *
*  @author   Chan_XM                                                         *
*  @email    chan_xm14@163.com			                                     *
*  @version  V1.0														     *
*  @date     2024/11/16													     *
*  @license  NON															 *
*****************************************************************************/
#include "transformation_cv.h"
#include <array>

// 本文件与 transformation_eg.cpp 的函数结构一一对应（两份实现互为参照）。
// 修改其中一侧的行为、签名或校验时，请同步检查另一侧，避免两套实现产生差异。

double CTransformation_CV::degree2Radian(double degree)
{
    return degree * TRANSFORM_CONST::RAD_PER_DEG;
}

double CTransformation_CV::radian2Degree(double radian)
{
    return radian * TRANSFORM_CONST::DEG_PER_RAD;
}

cv::Mat CTransformation_CV::rotDegree2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq)
{
    return rotRadian2Matrix(degree2Radian(theta1), degree2Radian(theta2), degree2Radian(theta3), rotSeq);
}

cv::Mat CTransformation_CV::rotRadian2Matrix(double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq)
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

cv::Vec3d CTransformation_CV::rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq)
{
    return rotMatrix2RotRadian(matrix, rotSeq) * TRANSFORM_CONST::DEG_PER_RAD;
}

bool CTransformation_CV::rotMatrix2RotDegree(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec)
{
    if (!rotMatrix2RotRadian(matrix, rotSeq, rotVec))
    {
        return false;
    }

    rotVec = rotVec * TRANSFORM_CONST::DEG_PER_RAD;
    return true;
}

cv::Vec3d CTransformation_CV::rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq)
{
    cv::Vec3d rotVec(0.0, 0.0, 0.0);

    // 失败时保持返回零向量；需要区分「输入非法」与「零旋转」请使用返回 bool 的重载
    rotMatrix2RotRadian(matrix, rotSeq, rotVec);

    return rotVec;
}

bool CTransformation_CV::rotMatrix2RotRadian(const cv::Mat& matrix, const E_ROTATION_SEQUENCE& rotSeq, cv::Vec3d& rotVec)
{
    rotVec = cv::Vec3d(0.0, 0.0, 0.0);

    cv::Mat matrix64;
    if (!toRotMatrix64(matrix, matrix64))
    {
        return false;
    }

    // 欧拉角（内旋）与固定角（外旋）等价：先按等价的固定角序列解出角度，再倒序即可
    if (isEulerRotationSequence(rotSeq))
    {
        cv::Vec3d fixedAngles(0.0, 0.0, 0.0);
        if (!rotMatrix2RotRadian(matrix, equivalentFixedSequence(rotSeq), fixedAngles))
        {
            return false;
        }

        rotVec = cv::Vec3d(fixedAngles[2], fixedAngles[1], fixedAngles[0]);
        return true;
    }

    // 欧拉角反解隐含「输入是纯旋转矩阵」这一前提：含缩放或镜像的矩阵会解出无意义的角度
    if (!isValidRotationMatrix64(matrix64))
    {
        return false;
    }

    // 12 种序列不各写一套公式，而是用带符号置换把任意序列共轭到两个规范序列之一：
    //   Tait-Bryan（三轴互不相同）  -> 规范 XYZ
    //   Proper Euler（首尾同轴）    -> 规范 ZXZ
    // 置换矩阵的行列式取 +1（纯旋转），因此共轭不改变旋转角的大小，只需还原符号。
    const E_ROTATION_SEQUENCE fixedSeq = rotationSequenceFixedForm(rotSeq);

    int firstAxis = 0, secondAxis = 1, thirdAxis = 2;
    rotationSequenceAxes(fixedSeq, firstAxis, secondAxis, thirdAxis);
    const bool properEuler = (firstAxis == thirdAxis);

    // 规范序列本身就是各自反解族的标准形式，共轭是空操作，直接跳过以省掉两次矩阵乘法
    //
    // 陷阱：这里绝不能先写 cv::Mat canonicalMatrix = matrix64; 再在分支里重新赋值。
    // 那样 canonicalMatrix 会先与调用者的矩阵共用缓冲区，随后
    // canonicalMatrix = Perm * matrix64 * Perm.t() 的赋值目标又恰好与表达式的操作数同缓冲区，
    // OpenCV 会就地复用该缓冲做 gemm，于是调用者的输入矩阵被悄悄改写：
    // 反解出的角度是对的，但入参已变，调用方再与逆运算结果比对必然对不上。
    // 所以规范矩阵要么直接引用入参（只读），要么由表达式新建，两种写法必须分开。
    cv::Mat canonicalMatrix;
    cv::Vec3d angleSigns(1.0, 1.0, 1.0);
    if (fixedSeq == E_ROTATION_SEQUENCE::E_SEQ_FIX_XYZ || fixedSeq == E_ROTATION_SEQUENCE::E_SEQ_FIX_ZXZ)
    {
        canonicalMatrix = matrix64;
    }
    else
    {
        const S_CONJUGATION& conjugation = sequenceConjugation(fixedSeq);
        canonicalMatrix = conjugation.Permutation * matrix64 * conjugation.Permutation.t();
        angleSigns = conjugation.AngleSigns;
    }

    cv::Vec3d canonicalAngles;
    if (properEuler)
    {
        canonicalZXZ2Angles(canonicalMatrix, canonicalAngles);
    }
    else
    {
        canonicalXYZ2Angles(canonicalMatrix, canonicalAngles);
    }

    rotVec = cv::Vec3d(canonicalAngles[0] * angleSigns[0],
        canonicalAngles[1] * angleSigns[1],
        canonicalAngles[2] * angleSigns[2]);
    return true;
}

cv::Mat CTransformation_CV::pose2HmMatrix(double x, double y, double z, double theta1, double theta2, double theta3, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    cv::Mat hmMatrix = cv::Mat::eye(4, 4, CV_64F);

    cv::Mat rotMatrix;

    if (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
    {
        rotMatrix = rotDegree2Matrix(theta1, theta2, theta3, rotSeq);
    }
    else
    {
        rotMatrix = rotRadian2Matrix(theta1, theta2, theta3, rotSeq);
    }

    rotMatrix.copyTo(hmMatrix(cv::Rect(0, 0, 3, 3)));

    hmMatrix.at<double>(0, 3) = x;
    hmMatrix.at<double>(1, 3) = y;
    hmMatrix.at<double>(2, 3) = z;

    return hmMatrix;
}

cv::Mat CTransformation_CV::pose2HmMatrix(const S_POSE& pose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    return pose2HmMatrix(pose.X, pose.Y, pose.Z, pose.R1, pose.R2, pose.R3, rotSeq, angleType);
}

S_POSE CTransformation_CV::hmMatrix2Pose(const cv::Mat& hmMatrix, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    S_POSE pose;

    // 失败时返回各分量均为零的位姿；需要区分「矩阵非法」与「零位姿」请使用返回 bool 的重载
    hmMatrix2Pose(hmMatrix, pose, rotSeq, angleType);

    return pose;
}

bool CTransformation_CV::hmMatrix2Pose(const cv::Mat& hmMatrix, S_POSE& pose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    pose = S_POSE();

    cv::Mat hmMatrix64;
    if (!toHmMatrix64(hmMatrix, hmMatrix64))
    {
        return false;
    }

    if (!isValidHmMatrix64(hmMatrix64))
    {
        return false;
    }

    // 旋转块是 ROI（内存不连续），clone 之后 at<double>() 与 cv::Rodrigues 的行为才确定
    const cv::Mat rotMatrix64 = hmMatrix64(cv::Rect(0, 0, 3, 3)).clone();

    cv::Vec3d rotAngles;
    const bool ok = (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
        ? rotMatrix2RotDegree(rotMatrix64, rotSeq, rotAngles)
        : rotMatrix2RotRadian(rotMatrix64, rotSeq, rotAngles);
    if (!ok)
    {
        return false;
    }

    pose.X = hmMatrix64.at<double>(0, 3);
    pose.Y = hmMatrix64.at<double>(1, 3);
    pose.Z = hmMatrix64.at<double>(2, 3);
    pose.R1 = rotAngles[0];
    pose.R2 = rotAngles[1];
    pose.R3 = rotAngles[2];

    return true;
}

cv::Mat CTransformation_CV::rotRadian2Matrix_Rodrigues(const double k1, const double k2, const double k3)
{
    cv::Mat vector = (cv::Mat_<double>(3, 1) << k1, k2, k3);
    cv::Mat rotMat;
    cv::Rodrigues(vector, rotMat);

    return rotMat;
}

cv::Mat CTransformation_CV::rotDegree2Matrix_Rodrigues(const double k1, const double k2, const double k3)
{
    return rotRadian2Matrix_Rodrigues(degree2Radian(k1), degree2Radian(k2), degree2Radian(k3));
}

cv::Vec3d CTransformation_CV::rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat)
{
    cv::Vec3d rotVec(0.0, 0.0, 0.0);

    // 失败时保持返回零向量；需要区分「输入非法」与「零旋转」请使用返回 bool 的重载
    rotMatrix2RotRadian_Rodrigues(rotMat, rotVec);

    return rotVec;
}

bool CTransformation_CV::rotMatrix2RotRadian_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec)
{
    rotVec = cv::Vec3d(0.0, 0.0, 0.0);

    // 形状/通道/深度校验，并统一转成 CV_64F（cv::Rodrigues 的输出深度跟随输入）
    cv::Mat rotMat64;
    if (!toRotMatrix64(rotMat, rotMat64))
    {
        return false;
    }

    if (!isValidRotationMatrix64(rotMat64))
    {
        return false;
    }

    cv::Mat rotVecMat;
    cv::Rodrigues(rotMat64, rotVecMat);

    rotVec[0] = rotVecMat.at<double>(0);
    rotVec[1] = rotVecMat.at<double>(1);
    rotVec[2] = rotVecMat.at<double>(2);

    // 与 Eigen 侧保持一致：近 pi 时固定轴向符号
    canonicalizeNearPiAxis(rotVec);

    return true;
}

cv::Vec3d CTransformation_CV::rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat)
{
    cv::Vec3d rotVec = rotMatrix2RotRadian_Rodrigues(rotMat);

    rotVec = rotVec * TRANSFORM_CONST::DEG_PER_RAD;

    return rotVec;
}

bool CTransformation_CV::rotMatrix2RotDegree_Rodrigues(const cv::Mat& rotMat, cv::Vec3d& rotVec)
{
    if (!rotMatrix2RotRadian_Rodrigues(rotMat, rotVec))
    {
        return false;
    }

    rotVec = rotVec * TRANSFORM_CONST::DEG_PER_RAD;
    return true;
}

cv::Mat CTransformation_CV::pose2HmMatrix_Rodrigues(const double x, const double y, const double z, const double k1, const double k2, const double k3, const E_ANGLE_TYPE& angleType)
{
    cv::Mat hmMatrix = cv::Mat::eye(4, 4, CV_64F);

    cv::Mat rotMatrix;

    if (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE)
    {
        rotMatrix = rotDegree2Matrix_Rodrigues(k1, k2, k3);
    }
    else
    {
        rotMatrix = rotRadian2Matrix_Rodrigues(k1, k2, k3);
    }

    rotMatrix.copyTo(hmMatrix(cv::Rect(0, 0, 3, 3)));

    hmMatrix.at<double>(0, 3) = x;
    hmMatrix.at<double>(1, 3) = y;
    hmMatrix.at<double>(2, 3) = z;

    return hmMatrix;
}

cv::Mat CTransformation_CV::pose2HmMatrix_Rodrigues(const S_POSE& pose, const E_ANGLE_TYPE& angleType)
{
    return pose2HmMatrix_Rodrigues(pose.X, pose.Y, pose.Z, pose.R1, pose.R2, pose.R3, angleType);
}

// ---------------------------------------------------------------------------
// 私有辅助：形状/深度校验与深度统一
// ---------------------------------------------------------------------------
bool CTransformation_CV::toRotMatrix64(const cv::Mat& rotMatrix, cv::Mat& rotMatrix64)
{
    if (rotMatrix.cols != 3 || rotMatrix.rows != 3)
    {
        return false;
    }

    if (rotMatrix.channels() != 1)
    {
        return false;
    }

    if (CV_MAT_DEPTH(rotMatrix.type()) != CV_32F && CV_MAT_DEPTH(rotMatrix.type()) != CV_64F)
    {
        return false;
    }

    // 统一转成 CV_64F：cv::Rodrigues 等函数输出深度跟随输入，混用会让 at<T> 读错数据
    if (rotMatrix.type() == CV_64F)
    {
        rotMatrix64 = rotMatrix;
    }
    else
    {
        rotMatrix.convertTo(rotMatrix64, CV_64F);
    }

    return true;
}

bool CTransformation_CV::toHmMatrix64(const cv::Mat& hmMatrix, cv::Mat& hmMatrix64)
{
    if (hmMatrix.cols != 4 || hmMatrix.rows != 4)
    {
        return false;
    }

    if (hmMatrix.channels() != 1)
    {
        return false;
    }

    if (CV_MAT_DEPTH(hmMatrix.type()) != CV_32F && CV_MAT_DEPTH(hmMatrix.type()) != CV_64F)
    {
        return false;
    }

    // 与 toRotMatrix64 保持一致：后续一律用 at<double> 读取，
    // 输入若是 CV_32F 而不转换，at<double> 会读到错误的数据
    if (hmMatrix.type() == CV_64F)
    {
        hmMatrix64 = hmMatrix;
    }
    else
    {
        hmMatrix.convertTo(hmMatrix64, CV_64F);
    }

    return true;
}

bool CTransformation_CV::isValidRotationMatrix64(const cv::Mat& rotMatrix64)
{
    // 正交性：R^T * R = I（Frobenius 范数）
    if (cv::norm(rotMatrix64.t() * rotMatrix64 - cv::Mat::eye(3, 3, CV_64F)) > TRANSFORM_TOL::CHECK_ORTHOGONAL)
    {
        return false;
    }

    // 行列式为 1：用于排除镜像矩阵（det = -1）
    return std::abs(cv::determinant(rotMatrix64) - 1.0) <= TRANSFORM_TOL::CHECK_ORTHOGONAL;
}

bool CTransformation_CV::isValidHmMatrix64(const cv::Mat& hmMatrix64)
{
    // 最后一行为 [0 0 0 1]
    if (std::abs(hmMatrix64.at<double>(3, 0)) > TRANSFORM_TOL::CHECK_ORTHOGONAL
        || std::abs(hmMatrix64.at<double>(3, 1)) > TRANSFORM_TOL::CHECK_ORTHOGONAL
        || std::abs(hmMatrix64.at<double>(3, 2)) > TRANSFORM_TOL::CHECK_ORTHOGONAL
        || std::abs(hmMatrix64.at<double>(3, 3) - 1.0) > TRANSFORM_TOL::CHECK_ORTHOGONAL)
    {
        return false;
    }

    // 旋转块是 ROI（内存不连续），clone 后再做正交性校验
    return isValidRotationMatrix64(hmMatrix64(cv::Rect(0, 0, 3, 3)).clone());
}

void CTransformation_CV::canonicalizeNearPiAxis(cv::Vec3d& rotVec)
{
    const double theta = cv::norm(rotVec);
    if (std::abs(theta - M_PI) >= TRANSFORM_TOL::BRANCH_NEAR_PI)
    {
        return;
    }

    // theta = pi 时 k 与 -k 表示同一个旋转；固定为「绝对值最大的分量为正」，
    // 与 Eigen 侧约定一致，避免同一旋转返回方向相反的旋转向量
    int pivot = 0;
    for (int i = 1; i < 3; ++i)
    {
        if (std::abs(rotVec[i]) > std::abs(rotVec[pivot]))
        {
            pivot = i;
        }
    }

    if (rotVec[pivot] < 0.0)
    {
        rotVec = cv::Vec3d(-rotVec[0], -rotVec[1], -rotVec[2]);
    }
}

// ---------------------------------------------------------------------------
// 旋转序列的通用实现：单轴旋转矩阵、两个规范序列的反解、共轭用的带符号置换
// ---------------------------------------------------------------------------
cv::Mat CTransformation_CV::buildAxisRotationMatrix(int axis, double angle)
{
    const double c = std::cos(angle);
    const double s = std::sin(angle);

    // 三个单轴旋转均按右手系构造（与 Eigen::AngleAxisd、OpenCV 的约定一致）：
    // 沿该轴正向看去为逆时针，符号写反后矩阵依然「看起来对」，改动时请注意
    cv::Mat rotMatrix = cv::Mat::eye(3, 3, CV_64F);

    switch (axis)
    {
    case 0:     // X
        rotMatrix.at<double>(1, 1) = c;     rotMatrix.at<double>(1, 2) = -s;
        rotMatrix.at<double>(2, 1) = s;     rotMatrix.at<double>(2, 2) = c;
        break;

    case 1:     // Y
        rotMatrix.at<double>(0, 0) = c;     rotMatrix.at<double>(0, 2) = s;
        rotMatrix.at<double>(2, 0) = -s;    rotMatrix.at<double>(2, 2) = c;
        break;

    default:    // Z
        rotMatrix.at<double>(0, 0) = c;     rotMatrix.at<double>(0, 1) = -s;
        rotMatrix.at<double>(1, 0) = s;     rotMatrix.at<double>(1, 1) = c;
        break;
    }

    return rotMatrix;
}

void CTransformation_CV::canonicalXYZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec)
{
    // 规范 Tait-Bryan：R = Rz(theta3) * Ry(theta2) * Rx(theta1)
    const double R11 = matrix64.at<double>(0, 0), R12 = matrix64.at<double>(0, 1);
    const double R21 = matrix64.at<double>(1, 0), R22 = matrix64.at<double>(1, 1);
    const double R31 = matrix64.at<double>(2, 0), R32 = matrix64.at<double>(2, 1), R33 = matrix64.at<double>(2, 2);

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

    rotVec = cv::Vec3d(theta1, theta2, theta3);
}

void CTransformation_CV::canonicalZXZ2Angles(const cv::Mat& matrix64, cv::Vec3d& rotVec)
{
    // 规范 Proper Euler：R = Rz(theta3) * Rx(theta2) * Rz(theta1)
    // 其中 R33 = cos(theta2)，R13 = sin(theta3)sin(theta2)，R23 = -cos(theta3)sin(theta2)，
    // R31 = sin(theta2)sin(theta1)，R32 = sin(theta2)cos(theta1)
    const double R11 = matrix64.at<double>(0, 0);
    const double R13 = matrix64.at<double>(0, 2);
    const double R21 = matrix64.at<double>(1, 0);
    const double R23 = matrix64.at<double>(1, 2);
    const double R31 = matrix64.at<double>(2, 0);
    const double R32 = matrix64.at<double>(2, 1);
    const double R33 = matrix64.at<double>(2, 2);

    const double sinTheta2 = std::sqrt(R13 * R13 + R23 * R23);     // |sin(theta2)|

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

    rotVec = cv::Vec3d(theta1, theta2, theta3);
}

cv::Mat CTransformation_CV::buildSequencePermutation(int firstAxis, int secondAxis, int thirdAxis, cv::Vec3d& angleSigns)
{
    // 目标规范轴：Tait-Bryan 用 (X, Y, Z)，Proper Euler 用 (Z, X, Z)
    const bool properEuler = (firstAxis == thirdAxis);

    const int targetFirst = properEuler ? 2 : 0;
    const int targetSecond = properEuler ? 0 : 1;
    const int targetThird = properEuler ? 2 : 2;

    cv::Mat permutation = cv::Mat::zeros(3, 3, CV_64F);
    permutation.at<double>(targetFirst, firstAxis) = 1.0;
    permutation.at<double>(targetSecond, secondAxis) = 1.0;

    if (!properEuler)
    {
        permutation.at<double>(targetThird, thirdAxis) = 1.0;
    }
    else
    {
        // 首尾同轴时第三个轴与第一个轴是同一个，剩下那个轴补到规范 Y 轴上
        const int remainingAxis = 3 - firstAxis - secondAxis;      // 0 + 1 + 2 == 3
        permutation.at<double>(1, remainingAxis) = 1.0;
    }

    // 必须是纯旋转（行列式为 +1）：为 -1 时把第一个轴对应的列取反
    if (cv::determinant(permutation) < 0.0)
    {
        for (int row = 0; row < 3; ++row)
        {
            permutation.at<double>(row, firstAxis) = -permutation.at<double>(row, firstAxis);
        }
    }

    double sign0 = 0.0, sign1 = 0.0, sign2 = 0.0;
    for (int row = 0; row < 3; ++row)
    {
        sign0 += permutation.at<double>(row, firstAxis);
        sign1 += permutation.at<double>(row, secondAxis);
        sign2 += permutation.at<double>(row, thirdAxis);
    }
    angleSigns = cv::Vec3d(sign0, sign1, sign2);

    return permutation;
}
// ---------------------------------------------------------------------------
// 齐次矩阵求逆 / 位姿求逆
// ---------------------------------------------------------------------------
bool CTransformation_CV::invHmMatrix(const cv::Mat& hmMatrix, cv::Mat& invMatrix)
{
    // 出参一律在读完入参之后才写出，因此允许 invMatrix 与 hmMatrix 是同一个对象（原地调用）。
    // 若照旧「进门先 invMatrix = Mat::eye(...)」，原地调用时入参会在被读取之前就被重绑成单位阵，
    // 求逆的输入于是变成单位阵本身：结果合法、返回 true，纯静默错误。
    cv::Mat hmMatrix64;
    if (!toHmMatrix64(hmMatrix, hmMatrix64) || !isValidHmMatrix64(hmMatrix64))
    {
        invMatrix = cv::Mat::eye(4, 4, CV_64F);		// 转换失败与校验失败同样给出单位阵
        return false;
    }

    // 刚体变换的逆有解析解：R^-1 = R^T，t^-1 = -R^T * t
    // 旋转块取自 ROI（内存不连续），clone 后再转置与相乘
    const cv::Mat rotMatrix64 = hmMatrix64(cv::Rect(0, 0, 3, 3)).clone();
    const cv::Mat rotTranspose = rotMatrix64.t();

    // 平移列同样是 ROI（内存不连续），clone 后再参与矩阵乘法
    const cv::Mat translation = hmMatrix64(cv::Rect(3, 0, 1, 3)).clone();
    const cv::Mat invTranslation = -rotTranspose * translation;

    cv::Mat result = cv::Mat::eye(4, 4, CV_64F);
    rotTranspose.copyTo(result(cv::Rect(0, 0, 3, 3)));
    invTranslation.copyTo(result(cv::Rect(3, 0, 1, 3)));

    invMatrix = result;
    return true;
}

bool CTransformation_CV::invPose(const S_POSE& pose, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    cv::Mat invMatrix;
    if (!invHmMatrix(pose2HmMatrix(pose, rotSeq, angleType), invMatrix))
    {
        outPose = S_POSE();		// 出参最后才写，允许 outPose 与 pose 是同一个对象
        return false;
    }

    return hmMatrix2Pose(invMatrix, outPose, rotSeq, angleType);
}

// ---------------------------------------------------------------------------
// 齐次矩阵复合 / 位姿复合
// ---------------------------------------------------------------------------
bool CTransformation_CV::composeHmMatrix(const cv::Mat& a, const cv::Mat& b, cv::Mat& outMatrix)
{
    // 先把两个入参都读完、校验完，再写出参：outMatrix 可能正是 a 或 b（原地调用），
    // 若照旧「进门先 outMatrix = Mat::eye(...)」，入参会在被读之前就被改成单位阵。
    cv::Mat a64;
    cv::Mat b64;
    if (!toHmMatrix64(a, a64) || !toHmMatrix64(b, b64)
        || !isValidHmMatrix64(a64) || !isValidHmMatrix64(b64))
    {
        outMatrix = cv::Mat::eye(4, 4, CV_64F);
        return false;
    }

    // 先算到新建的 Mat 再绑定出参：直接写 outMatrix = a64 * b64 时，若 outMatrix 正是 a，
    // gemm 会与自己的输入共用同一块缓冲区
    const cv::Mat product = a64 * b64;
    outMatrix = product;
    return true;
}

bool CTransformation_CV::composePose(const S_POSE& a, const S_POSE& b, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    cv::Mat composedMatrix;
    if (!composeHmMatrix(pose2HmMatrix(a, rotSeq, angleType), pose2HmMatrix(b, rotSeq, angleType), composedMatrix))
    {
        outPose = S_POSE();		// 出参最后才写，允许 outPose 与 a / b 是同一个对象
        return false;
    }

    return hmMatrix2Pose(composedMatrix, outPose, rotSeq, angleType);
}

// ---------------------------------------------------------------------------
// 位姿插值
// ---------------------------------------------------------------------------
bool CTransformation_CV::interpolatePose(const S_POSE& from, const S_POSE& to, double t, S_POSE& outPose, const E_ROTATION_SEQUENCE& rotSeq, const E_ANGLE_TYPE& angleType)
{
    // 这里不预置 outPose：它可能就是 from / to 本身（原地调用），提前清零会毁掉入参。
    // 末尾的 hmMatrix2Pose 在校验失败时同样会把 outPose 置零，失败语义不变。
    const bool isDegree = (angleType == E_ANGLE_TYPE::E_TYPE_DEGREE);
    const cv::Mat fromRot = isDegree
        ? rotDegree2Matrix(from.R1, from.R2, from.R3, rotSeq)
        : rotRadian2Matrix(from.R1, from.R2, from.R3, rotSeq);
    const cv::Mat toRot = isDegree
        ? rotDegree2Matrix(to.R1, to.R2, to.R3, rotSeq)
        : rotRadian2Matrix(to.R1, to.R2, to.R3, rotSeq);

    // 旋转沿测地线插值：先用 Rodrigues 求出相对旋转的轴角（模长即相对转角，
    // 且必落在 [0, pi]），再按比例缩放该旋转向量，因此 t 在 [0,1] 内走最短路径，
    // 超出 [0,1] 时自然退化为外插。
    // 注意：相对转角恰为 pi 时轴向符号本身不唯一，插值路径由 cv::Rodrigues 的实现决定。
    const cv::Mat relRotMatrix = fromRot.t() * toRot;

    cv::Mat relRotVec;
    cv::Rodrigues(relRotMatrix, relRotVec);

    cv::Mat stepRotVec = t * relRotVec;
    cv::Mat stepRotMatrix;
    cv::Rodrigues(stepRotVec, stepRotMatrix);

    const cv::Mat rotMatrix = fromRot * stepRotMatrix;

    // 平移按线性插值
    cv::Mat hmMatrix = cv::Mat::eye(4, 4, CV_64F);
    rotMatrix.copyTo(hmMatrix(cv::Rect(0, 0, 3, 3)));
    hmMatrix.at<double>(0, 3) = (1.0 - t) * from.X + t * to.X;
    hmMatrix.at<double>(1, 3) = (1.0 - t) * from.Y + t * to.Y;
    hmMatrix.at<double>(2, 3) = (1.0 - t) * from.Z + t * to.Z;

    return hmMatrix2Pose(hmMatrix, outPose, rotSeq, angleType);
}

const CTransformation_CV::S_CONJUGATION& CTransformation_CV::sequenceConjugation(E_ROTATION_SEQUENCE fixedSeq)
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