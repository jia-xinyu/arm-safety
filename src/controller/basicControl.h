/*! 
 * @file basicControl.h
 * @brief Some basic controllers for trajectory tracking
 */

#include "utilities/cppTypes.h"   // sgn()

/*!
 * Proportional (P)
 * q_des = command; q_data = measurement
 */
template <typename T>
DVec<T> pCtrl( const DVec<T>& Kp, const DVec<T>& q_des, const DVec<T>& q_data) {
  const size_t len = q_des.size();

  DVec<T> result(len);
  for (size_t i = 0; i < len; ++i) {
    result[i] = Kp[i] * (q_des[i] - q_data[i]);
  }
  return result;
}


/*!
 * Proportional-Derivative (PD)
 * q_err = (q_des-q_data); v_err = (v_des-v_data); 
 */
template <typename T>
DVec<T> pdCtrl( const DVec<T>& Kp, const DVec<T>& q_err, 
                const DVec<T>& Kd, const DVec<T>& v_err ) {
  const size_t len = q_err.size();

  DVec<T> result(len);
  for (size_t i = 0; i < len; ++i) {
    result[i] = Kp[i] * q_err[i] + Kd[i] * v_err[i];
  }
  return result;
}


/*!
 * Proportional-Integral-Derivative (PID)
 * q_err = (q_des-q_data); v_err = (v_des-v_data); 
 */
template <typename T>
DVec<T> pidCtrl(const DVec<T>& Kp, const DVec<T>& q_err, 
                const DVec<T>& Kd, const DVec<T>& v_err,
                const DVec<T>& Ki, T dt) {
  const size_t len = q_err.size();

  // Integral term
  static DVec<T> q_err_total = DVec<T>::Zero(len, 1);
  q_err_total += q_err * dt;

  DVec<T> result(len);
  for (size_t i = 0; i < len; ++i) {
    result[i] = Kp[i] * q_err[i] + Ki[i] * q_err_total[i] + Kd[i] * v_err[i];
  }
  return result;
}


/*!
 * Super-twisting sliding mode control (ST-SMC)
 */
template <typename T>
DVec<T> stSMC(const DVec<T>& q_err, const DVec<T>& v_err,
              const DVec<T>& T1, const DVec<T>& T2, 
              const DVec<T>& eta, T dt) {
  const size_t len = q_err.size();
  
  DVec<T> S = v_err + eta * q_err;
  static DVec<T> sigma = DVec<T>::Zero(len, 1);
  DVec<T> result(len);

  // Integral term
  for (size_t i = 0; i < len; ++i) {
    sigma[i] += T2[i] * sgn(S[i]) * dt;
    result[i] = T1[i] * pow(abs(S[i]), 0.5) * sgn(S[i]) * dt + sigma[i];
  }

  return result;
}
