#include "allan_acc.h"

using namespace imu_calib;

AllanAcc::AllanAcc(std::string name, int maxCluster)
    : m_name(name), numData(0), numCluster(maxCluster) {
  utils::Info() << "[" << m_name << "] "
            << " num of cluster: " << numCluster << std::endl;
}

AllanAcc::~AllanAcc() {
  m_rawData.clear();
  m_thetas.clear();
  mFactors.clear();
}

void AllanAcc::pushRadPerSec(double data, double time) {
  m_rawData.push_back(AccData(data * 57.3 * 3600, time));
  numData++;
}

void AllanAcc::pushDegreePerSec(double data, double time) {
  m_rawData.push_back(AccData(data * 3600, time));
  numData++;
}

void AllanAcc::pushMPerSec2(double data, double time) {
  m_rawData.push_back(AccData(data, time));
  numData++;
}

void AllanAcc::calc() {
  utils::Info() << "[" << m_name << "] "
            << " number of data: " << numData << std::endl;
  if (numData < 10000)
    utils::Warning() << "[" << m_name << "] "
              << " Too few data!" << std::endl;

  double start_t = m_rawData.begin()->t;
  double end_t = m_rawData[numData - 1].t;
  utils::Info() << "[" << m_name << "] "
            << " start time: " << start_t << std::endl;
  utils::Info() << "[" << m_name << "] "
            << " end time:   " << end_t << std::endl;
  utils::Info() << "[" << m_name << "] "
            << " dt: " << (end_t - start_t) << " s" << std::endl << "                 " 
                       << (end_t - start_t) / 60 << " min" << std::endl << "                 " 
                       << (end_t - start_t) / 3600 << " h" << std::endl;

  if ((end_t - start_t) / 60 < 10)
    utils::Warning() << "[" << m_name << "] "
              << " Too short time!" << std::endl;

  m_freq = getAvgFreq();
  utils::Info() << "[" << m_name << "] "
            << " freq: " << m_freq << std::endl;

  double period = getAvgPeriod();
  utils::Info() << "[" << m_name << "] "
            << " period: " << period << std::endl;

  m_thetas = calcThetas(m_freq);

  initStrides();

  mVariance = calcVariance(period);
}

std::vector<double> AllanAcc::getVariance() const { return mVariance; }

std::vector<double> AllanAcc::getDeviation() {
  double period = getAvgPeriod();

  std::vector<double> sigma2 = calcVariance(period);
  std::vector<double> sigma;

  for (auto &sig : sigma2) {
    sigma.push_back(sqrt(sig));
  }
  return sigma;
}

std::vector<double> AllanAcc::getTimes() {
  double period = getAvgPeriod();
  std::vector<double> time(numFactors, 0.0);
  for (int i = 0; i < numFactors; i++) {
    int factor = mFactors[i];
    time[i] = period * factor;
  }
  return time;
}

std::vector<int> AllanAcc::getFactors() const { return mFactors; }

double AllanAcc::getFreq() const { return m_freq; }

std::vector<double> AllanAcc::calcVariance(double period) {
  std::vector<double> sigma2(numFactors, 0.0);

  for (int i = 0; i < numFactors; i++) {
    int factor = mFactors[i];
    double clusterPeriod2 = (period * factor) * (period * factor);
    double divided = 2 * clusterPeriod2 * (numData - 2 * factor);
    int max = numData - 2 * factor;

    for (int k = 0; k < max; k++) {
      double temp =
          (m_thetas[k + 2 * factor] - 2 * m_thetas[k + factor] + m_thetas[k]);
      sigma2[i] += (temp * temp);
    }

    // utils::Debug() << "sigma2 " << sigma2[i] << std::endl;
    sigma2[i] = sigma2[i] / divided;
  }

  return sigma2;
}

std::vector<double> AllanAcc::calcThetas(const double freq) {
  std::vector<double> thetas;

  double sum = 0;
  for (auto &acc : m_rawData) {
    sum += acc.a;
    thetas.push_back(sum / freq);
  }
  return thetas;
}

void AllanAcc::initStrides() {

  int mode = numData / 2;
  unsigned int maxStride = 1;
  int shft = 0;
  while (mode) {
    mode = mode >> 1;
    maxStride = 1 << shft;
    shft++;
  }
  // utils::Debug() << "[" << m_name << "] "
  //           << " mode: " << mode << std::endl;
  // utils::Debug() << "[" << m_name << "] "
  //           << " shft: " << shft << std::endl;

  std::vector<double> avgFactors = getLogSpace(0, log10(maxStride));
  // utils::Debug() << "[" << m_name << "] "
  //           << " avg factors: " << avgFactors.size( ) << std::endl;

  for (int i = 0; i < numCluster; i++) {
    // utils::Debug() << "[" << m_name << "] "
    //           << " avg factors: " << i << " " << avgFactors[i] << std::endl;
    avgFactors[i] = ceil(avgFactors[i]);
  }

  std::vector<int> factors(numCluster, 0);

  numFactors = 1;
  factors[0] = (int)avgFactors[0];

  for (int i = 1; i < numCluster; i++) {
    // utils::Debug() << "[" << m_name << "] "
    //           << " avg factors: " << i << " " << avgFactors[i] << std::endl;
    if (avgFactors[i] != avgFactors[i - 1]) {
      factors[numFactors] = (int)avgFactors[i];
      numFactors++;
    }
  }

  mFactors = factors;

  // utils::Debug() << "[" << m_name << "] "
  //           << " number of factors: " << numFactors << std::endl;
}

std::vector<double> AllanAcc::getLogSpace(float a, float b) {
  std::vector<double> logSpace;

  double start = pow(10, a);
  double end = pow(10, b);
  double progression = pow(end / start, (float)1 / (numCluster - 1));

  logSpace.push_back(start);
  for (int i = 1; i < numCluster; i++) {
    logSpace.push_back(logSpace[i - 1] * progression);
  }
  // utils::Debug() << "[" << m_name << "] "
  //           << " size of log space: " << logSpace.size( ) << std::endl;
  return logSpace;
}

double AllanAcc::getAvgDt() {
  double sum_dt = 0.0;
  double start_t = m_rawData[0].t;
  bool first = true;
  for (auto &acc : m_rawData) {
    if (!first)
      sum_dt += (acc.t - start_t);
    start_t = acc.t;
    first = false;
  }
  return sum_dt / (numData - 1);
}
