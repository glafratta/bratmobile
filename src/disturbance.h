#ifndef DISTURBANCE_H
#include "robot.h"
#include "threshold.h"
#include "box2d_helpers.h"
#include <algorithm>
#include <stdexcept>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp> //useful down the line! (graphTools)
#include <opencv2/tracking.hpp>
#include <opencv2/video/tracking.hpp> //kalman filter


typedef unsigned int AffordanceIndex; //was thinking of this being a character but doesn't have to be maybe enum is fine



struct CompareY{
	template <typename T>
    bool operator() ( T a, T b ){ //
        return a.y <=b.y;
	}
}; 

struct CompareX{
    template <typename T>
	bool operator()(T a, T b){
		return a.x<=b.x;
	}
};

template <typename C>
std::vector <C> arrayToVec(C* c, int ct){
	std::vector <C> result;
	for (int i=0; i<ct; i++){
		result.push_back(*c);
		c++;
	}
	return result;
}


class ControlInterface;
class Bundle;
/**
* Contains features of disturbances
*/
struct BodyFeatures{
    b2Transform pose {b2Transform(b2Vec2(0,0), b2Rot(0))} ;
    float halfLength=MIN_BODY_DIMENSION;//x
    float halfWidth=MIN_BODY_DIMENSION; //y
    float shift=0.0f;
    b2BodyType bodyType = b2_dynamicBody;

    b2Shape::Type shape = b2Shape::e_polygon;
    bool attention=false; //attention is used to indicate that the disturbance is the initial disturbance of a task and is being tracked by the robot using the attention window

    BodyFeatures(){}

    BodyFeatures(b2Transform _pose):pose(_pose){}

    void setHalfLength(const float & f);

    void setHalfWidth(const float & f);

    /**
    * Returns true if it matches the input body features
    * @param bf input body features
    * @param v pointer to float, scalar representing difference between features
    * @param t estimated 2d transform (matching against an expected disturbance)
    */
    bool match(const BodyFeatures&, Bundle * bundle=NULL, b2Transform t=b2Transform_zero)const;

    float width()const;

    float length()const;

    float area()const;

    std::vector <b2Vec2> vertices()const;

    std::vector <cv::Point2f> vertices_cv()const; //global vertices

    bool is_point()const;

    Bundle get_bundle();
};


struct Disturbance{ 

    AffordanceIndex affordanceIndex = NONE; //not using the enum because in the future we might want to add more affordances
    bool valid= 0;
    bool rotation_valid=0;    
    BodyFeatures bf=BodyFeatures(b2Transform(b2Vec2(10000, 10000), b2Rot(M_PI)));

    Disturbance(){};
    Disturbance(AffordanceIndex i);
    
    Disturbance(AffordanceIndex i, b2Vec2 p);

    Disturbance(AffordanceIndex i, b2Vec2 p, float a);

    Disturbance(BodyFeatures _bf): bf(_bf);

    Disturbance(b2Body* b);

    float getAngle(b2Transform);

    float getAngle(b2Body* b);

    void setPosition(b2Vec2 pos);
    
    void setPosition(float x, float y);

    b2Vec2 getPosition()const;

    bool isValid()const;

    AffordanceIndex getAffIndex()const;

    void set_affordance(AffordanceIndex a);

    void invalidate();

    void validate();

    b2Transform pose()const;

    void setPose(b2Transform t);

    void setAsBox(float w, float l);

    BodyFeatures bodyFeatures()const;


    float halfLength();

    float halfWidth();

    std::vector <b2Vec2> vertices()const; //global vertices

   // bool operator==(const Disturbance & d);

    bool operator==(const Disturbance & d)const;

}; 


struct simResult{
    enum resultType {successful =0, crashed =1, safeForNow=2}; //successful =0, crashed =1, safeForNow=2
    resultType resultCode= resultType::successful;
    Disturbance collision;
    //bool valid = 0;
    b2Transform endPose = b2Transform(b2Vec2(0.0, 0.0), b2Rot(0));
    int step=0;


    simResult(){}

    simResult(resultType code): resultCode(code){
     //   valid =1;
    }

    simResult(resultType code, Disturbance obst): resultCode(code), collision(obst){
       // valid =1;
    }
};

std::vector <b2Vec2> GetLocalPoints( std::vector <b2Vec2>, const b2Body *);

#endif