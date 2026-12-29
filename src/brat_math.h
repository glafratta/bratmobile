#ifndef BRAT_MATH_H
#define BRAT_MATH_H

#include "task.h"

namespace math {

	void MulT(const b2Transform& deltaPose, b2Transform& pose);

	void MulT(const b2Transform&, State& );

	void MulT(const b2Transform&, TransitionSystem&);

	void MulT(const b2Transform&, Disturbance&);

	void InvMul(const b2Transform& deltaPose, b2Transform& pose);

	void InvMul(const b2Transform&, State& );

	void InvMul(const b2Transform&, TransitionSystem&);

	void InvMul(const b2Transform&, Disturbance&);

};

/**
 * @brief Calculates transform between disturbance poses
 * 
 * @param result 
 * @param t_new transform of the new disturbance
 * @param t_tracked transform of tracked disturbance
 */
void calc_transform(b2Transform & result, b2Transform t_new, b2Transform t_prev);

bool isTurning(Direction);
#endif