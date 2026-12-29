#include "brat_math.h"
#include "box2d_helpers.h"


void math::MulT(const b2Transform& deltaPose, b2Transform& pose){
	pose =b2MulT(deltaPose, pose);
}

void math::MulT(const b2Transform& deltaPose, State& state){
	math::MulT(deltaPose, state.endPose);
	math::MulT(deltaPose, state.start);
	math::MulT(deltaPose, state.Dn);
	math::MulT(deltaPose, state.Di);

}


void math::MulT(const b2Transform& deltaPose, TransitionSystem& g){
	auto vPair =boost::vertices(g);
	for (auto vIt= vPair.first; vIt!=vPair.second; ++vIt){ //each node is adjusted in explorer, so now we update
		if (*vIt!=MOVING_VERTEX){
			math::MulT(deltaPose, g[*vIt]);
		}
		else{
			math::MulT(deltaPose, g[*vIt].Di);
			math::MulT(deltaPose, g[*vIt].Dn);
		}
	}
}

void math::MulT(const b2Transform& deltaPose, Disturbance& d){
	if (d.affordance!=NONE){
		math::MulT(deltaPose, d.bf.pose);
	}
}


//
void math::InvMul(const b2Transform& deltaPose, b2Transform& pose){
	pose =b2help::InvMul(deltaPose, pose);
}

void math::InvMul(const b2Transform& deltaPose, State& state){
	math::InvMul(deltaPose, state.endPose);
	math::InvMul(deltaPose, state.start);
	math::InvMul(deltaPose, state.Dn);
	math::InvMul(deltaPose, state.Di);

}



void math::InvMul(const b2Transform& deltaPose, TransitionSystem& g){
	auto vPair =boost::vertices(g);
	for (auto vIt= vPair.first; vIt!=vPair.second; ++vIt){ //each node is adjusted in explorer, so now we update
		if (*vIt!=0){
			math::InvMul(deltaPose, g[*vIt]);
		}
		else{
			math::InvMul(deltaPose, g[*vIt].Di);
			math::InvMul(deltaPose, g[*vIt].Dn);
		}
	}
}

void math::InvMul(const b2Transform& deltaPose, Disturbance& d){
	if (d.affordance!=NONE){
		math::InvMul(deltaPose, d.bf.pose);
	}
}


void calc_transform(b2Transform & result, b2Transform t_new, b2Transform t_prev){
    float dot=b2Dot(t_new.p, t_prev.p);
    float denom=(t_new.p.Length() * t_prev.p.Length());
    float cos_angle= dot/denom;
    float angle=0;
    if (fabs(cos_angle)<=1){
        angle=acosf(cos_angle); //[0, pi]
        b2Transform pov_prev=b2MulT(t_prev, t_new); //position of new d from prev perspective
        if (pov_prev.p.y<0){
            angle=-angle;
        }
    }
    float distance=t_new.p.Length()-t_prev.p.Length();
    result.q.Set(angle);
    result.p.x=result.q.c*distance;
    result.p.y=result.q.s*distance;
}

bool isTurning(Direction d) {
    return d == LEFT || d == RIGHT;
}