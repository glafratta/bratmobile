#include "disturbance.h"

bool BodyFeatures::match(const BodyFeatures& bf, Bundle * bundle, b2Transform t)const{
    float hypothenuse_square= pow(bf.pose.p.Length(), 2); //assumes robot-centric perspective
    float adj_side_square=pow(bf.pose.p.Length()*t.q.c, 2);
    float distance_adjust= sqrt(hypothenuse_square-adj_side_square);
     float diff_x=pose.p.x -bf.pose.p.x;//-t.q.s*distance_adjust
    float diff_y=pose.p.y-bf.pose.p.y; //+t.q.c*distance_adjust
   //InvMul float diff_transform=bf.pose.p.Length()- pose.p.Length();
    float diff_w=halfWidth-bf.halfWidth;
    float diff_l=halfLength-bf.halfLength;
    bool match_x=fabs(diff_x)<D_POSE_MARGIN+ fabs(t.q.s*distance_adjust);
    bool match_y=fabs(diff_y)<D_POSE_MARGIN+fabs(t.q.c*distance_adjust);
    bool match_distance=pose.p.Length()-bf.pose.p.Length()<D_POSE_MARGIN;
    bool match_w=fabs(diff_w)<D_DIMENSIONS_MARGIN;
    bool match_h=fabs(diff_l)<D_DIMENSIONS_MARGIN;
    if (bundle!=NULL){
        *bundle=Bundle(diff_x, diff_y, 0, diff_w, diff_l);
    }
    //return match_x && match_y && match_w && match_h;
    return match_w && match_h && match_distance;
}

std::vector <b2Vec2> BodyFeatures::vertices()const{
    std::vector <b2Vec2> result;
    result.push_back(b2Vec2(halfWidth, halfLength));
    result.push_back(b2Vec2(halfWidth, -halfLength));
    result.push_back(b2Vec2(-halfWidth, halfLength));
    result.push_back(b2Vec2(-halfWidth, -halfLength)); //make upright box
    for (b2Vec2& v: result){
        v=b2Mul(pose, v);
    }
    return result;
}

std::vector <cv::Point2f> BodyFeatures::vertices_cv()const{
    std::vector <b2Vec2> vb2d=vertices();
    std::vector <cv::Point2f> result;
    for (const b2Vec2 & v: vb2d){
        result.push_back(cv::Point2f(v.x, v.y));
    }
    return result;
}



std::vector <b2Vec2> Disturbance::vertices()const{
    std::vector <b2Vec2> result;
    if (getAffIndex()==NONE){
        return result;
    }
    result= bf.vertices();
    return result;

}

float Disturbance::getAngle(b2Transform t){ //gets the angle of an Disturbance wrt to another Disturbance (robot)
        //reference is position vector 2. If the angle >0 means that Disturbance 1 is to the left of Disturbance 2
        float angle;
        b2Vec2 thisToB;
        thisToB.x = getPosition().x-t.p.x;
        thisToB.y = getPosition().y - t.p.y;
        float cosA = (thisToB.x * cos(t.q.GetAngle())+ thisToB.y*sin(t.q.GetAngle()))/thisToB.Length();
        angle = acos(cosA);
        return angle;
    }

void BodyFeatures::setHalfLength(const float & f){
    if (f<MIN_BODY_DIMENSION){
        halfLength=MIN_BODY_DIMENSION;
    }
    else{
        halfLength=f;
    }
}

void BodyFeatures::setHalfWidth(const float & f){
    if (f<MIN_BODY_DIMENSION){
        halfWidth=MIN_BODY_DIMENSION;
    }
    else{
        halfWidth=f;
    }
}

float BodyFeatures::width()const{
    return halfWidth*2;
}

float BodyFeatures::length()const{
    return halfLength*2;
}

float BodyFeatures::area()const{
    return width()*length();
}

bool BodyFeatures::is_point()const{
    return halfWidth==MIN_BODY_DIMENSION && halfLength==MIN_BODY_DIMENSION;
}

Bundle BodyFeatures::get_bundle(){
    return Bundle(pose.p.x, pose.p.y, pose.q.GetAngle(), halfWidth, halfLength);
}

bool Disturbance::operator==(const Disturbance & d)const{
    bool _position=std::round(bf.pose.p.x*100)/100==std::round(d.bf.pose.p.x*100)/100 && std::round(bf.pose.p.y*100)/100==std::round(d.bf.pose.p.y*100)/100;
    bool _pose=_position && (bf.pose.q.GetAngle()==d.bf.pose.q.GetAngle());
    bool dim=(bf.halfLength==d.bf.halfLength) && (bf.halfWidth==d.bf.halfWidth);
    bool aff=affordanceIndex==d.affordanceIndex;
    return _pose && dim && aff;
}

std::vector <b2Vec2> GetLocalPoints( std::vector <b2Vec2> pts, const b2Body * body){
	std::vector <b2Vec2> result;
	for (b2Vec2 p:pts){
		result.push_back(body->GetLocalPoint(p));
	}
	return result;
}

Disturbance::Disturbance(AffordanceIndex i){
    affordanceIndex = i;
}

Disturbance::Disturbance(AffordanceIndex i, b2Vec2 p){
    affordanceIndex = i;
    bf.pose.Set(p, 0);
    valid =1;
}    

Disturbance::Disturbance(AffordanceIndex i, b2Vec2 p, float a){
    affordanceIndex = i;
    bf.pose.Set(p, a);
    valid =1;
}    

Disturbance::Disturbance(BodyFeatures _bf): bf(_bf){
    affordanceIndex=AVOID;
} 

Disturbance::Disturbance(b2Body* b){
    bf.pose=b->GetTransform(); //global
    b2Fixture * fixture =b->GetFixtureList();
    bf.shape=(fixture->GetShape()->GetType());
    valid=1;
    if (bf.shape==b2Shape::e_polygon){
        b2PolygonShape * poly=(b2PolygonShape*)fixture->GetShape();
        std::vector <b2Vec2> local_vertices=arrayToVec(poly->m_vertices, poly->m_count);
        CompareX compareX;
        CompareY compareY;
        float minx=(std::min_element(local_vertices.begin(), local_vertices.end(), compareX)).base()->x;
        float miny=(std::min_element(local_vertices.begin(), local_vertices.end(), compareY)).base()->y;
        float maxx=(std::max_element(local_vertices.begin(), local_vertices.end(), compareX)).base()->x;
        float maxy=(std::max_element(local_vertices.begin(), local_vertices.end(), compareY)).base()->y;
        bf.halfLength=(fabs(maxy-miny))/2; //local coordinates
        bf.halfWidth=(fabs(maxx-minx))/2;
    }
    bf.attention=true;
    affordanceIndex=1;
}

b2Vec2 Disturbance::getPosition()const{
    return bf.pose.p;
}

bool Disturbance::isValid()const{
    return valid;
}

float Disturbance::getAngle(b2Body* b){
    return getAngle(b->GetTransform());
}

void Disturbance::setPosition(b2Vec2 pos){
    bf.pose.p.Set(pos.x, pos.y);
}

void Disturbance::setPosition(float x, float y){
    bf.pose.p.Set(x, y);
}

AffordanceIndex Disturbance::getAffIndex()const{
    return affordanceIndex;
}

void Disturbance::set_affordance(AffordanceIndex a){
    affordanceIndex=a;
}

void Disturbance::invalidate(){
    valid =0;
}

void Disturbance::validate(){
    valid=1;
}

b2Transform Disturbance::pose()const{
    return bf.pose;
}

void Disturbance::setPose(b2Transform t){
    bf.pose=t;
}

void Disturbance::setAsBox(float w, float l){
    bf.halfLength=l;
    bf.halfWidth=w;
}

BodyFeatures Disturbance::bodyFeatures()const{
    return bf;
}

float Disturbance::halfLength(){
    return bf.halfLength;
}

float Disturbance::halfWidth(){
    return bf.halfWidth;
}