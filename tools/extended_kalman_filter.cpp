#include "extended_kalman_filter.hpp"

#include <cmath>
#include <numeric>
#include <string>

namespace tools
{
namespace
{
// 卡方分布 95% 上分位数 (即 chi2.ppf(0.95, dof))。
// NIS/NEES 检验：统计量超过该阈值才判为「失败」。
// 底层框架不写死观测维度，按自由度动态取阈值以保证跨项目复用。
// 常见小自由度用查表；其余用 Wilson-Hilferty 近似 (dof 稍大即足够准)。
double chi2_upper_95(int dof)
{
  static const double table[] = {
    0.0,     // dof=0 占位
    3.841,   // 1
    5.991,   // 2
    7.815,   // 3
    9.488,   // 4
    11.070,  // 5
    12.592,  // 6
    14.067,  // 7
    15.507,  // 8
    16.919,  // 9
    18.307   // 10
  };
  if (dof >= 1 && dof <= 10) return table[dof];
  if (dof <= 0) return 0.0;

  // Wilson-Hilferty 近似：z_{0.95}=1.6448536。
  constexpr double z = 1.6448536269514722;
  const double a = 2.0 / (9.0 * dof);
  const double t = 1.0 - a + z * std::sqrt(a);
  return dof * t * t * t;
}
}  // namespace

ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
  data["nis"] = 0.0;
  data["nees"] = 0.0;
  data["nis_fail"] = 0.0;
  data["nees_fail"] = 0.0;
  data["recent_nis_failures"] = 0.0;
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  Eigen::VectorXd x_prior = x;
  Eigen::MatrixXd P_prior = P;

  // NIS 须用「先验新息」：更新前的 innovation 和先验新息协方差 S。
  // 原实现在 x/P 更新后再算 residual/S，使 NIS 失去统计意义。
  Eigen::VectorXd innovation = z_subtract(z, h(x_prior));
  Eigen::MatrixXd S = H * P_prior * H.transpose() + R;

  Eigen::MatrixXd K = P_prior * H.transpose() * S.inverse();

  // Stable Compution of the Posterior Covariance
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  P = (I - K * H) * P_prior * (I - K * H).transpose() + K * R * K.transpose();

  x = x_add(x, K * innovation);

  /// 卡方检验
  double nis = innovation.transpose() * S.inverse() * innovation;
  double nees = (x - x_prior).transpose() * P.inverse() * (x - x_prior);

  // 卡方检验阈值：自由度 = 观测维度，随观测向量长度而变，不写死。
  // 底层框架不假设固定观测维度，保证换项目后不同量测模型都能复用。
  const int dof = static_cast<int>(z.size());
  const double nis_threshold = chi2_upper_95(dof);
  const double nees_threshold = chi2_upper_95(static_cast<int>(x.size()));

  // 每帧先复位诊断标志，避免「一次失败后永久粘 1」。
  data["nis_fail"] = 0;
  data["nees_fail"] = 0;
  if (nis > nis_threshold) nis_count_++, data["nis_fail"] = 1;
  if (nees > nees_threshold) nees_count_++, data["nees_fail"] = 1;
  total_count_++;
  last_nis = nis;

  recent_nis_failures.push_back(nis > nis_threshold ? 1 : 0);

  if (recent_nis_failures.size() > window_size) {
    recent_nis_failures.pop_front();
  }

  int recent_failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
  double recent_rate = static_cast<double>(recent_failures) / recent_nis_failures.size();

  // 诊断残差按观测维度存，键名通用化 (residual_0/1/...)，不绑定具体项目的量测含义。
  for (int i = 0; i < innovation.size(); i++)
    data["residual_" + std::to_string(i)] = innovation[i];
  data["nis"] = nis;
  data["nees"] = nees;
  data["recent_nis_failures"] = recent_rate;

  return x;
}

}  // namespace tools