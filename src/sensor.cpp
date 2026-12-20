#include "sensor.h"

bool Pointf::isin(Pointf tl, Pointf br){
	bool result= this->x>tl.x & this->x<br.x & this->y>br.y& this->y<tl.y;
	return result;
}


float length(cv::Point2f const& p){
	return sqrt(pow(p.x,2)+ pow(p.y, 2));
}


float angle(cv::Point2f const& p){
	return atan2(p.y, p.x);
}

bool operator <(Pointf const & p1, Pointf const& p2){
	float a1 = angle(p1);
	float l1=length(p1);
	float a2=angle(p2);
	float l2=length(p2); 
	return std::tie(a1, l1)< std::tie(a2, l2);
}	

bool operator >(const Pointf& p1,  const Pointf& p2){
	return p2<p1;
}

b2Vec2 getb2Vec2(cv::Point2f p){
	return b2Vec2(p.x,p.y);

}


Pointf Polar2f(float radius, float angle){
	float x = radius *cos(angle);
	float y = radius *sin(angle);
	return Pointf(x,y);
}



std::pair <bool, BodyFeatures> bounding_rotated_box(std::vector <cv::Point2f>nb){
    for (cv::Point2f & p: nb){
        p.x= round(p.x*100)/100;
        p.y=round(p.y*100)/100;
    }
    std::pair <bool, BodyFeatures> result(0, BodyFeatures());
    if (nb.empty()){
        return result;
    }
    cv::RotatedRect rotated_rect = cv::minAreaRect(nb);
    if (std::min(rotated_rect.size.width, rotated_rect.size.height)>MIN_BODY_DIMENSION){
        if (rotated_rect.size.width>rotated_rect.size.height){
            result.second.halfLength =rotated_rect.size.width/2; //NVM THIS ///THEY ARE SWAPPED IN OPENCV DO NOT TOUCH
            result.second.halfWidth = rotated_rect.size.height/2;
            if (rotated_rect.angle>90){
                rotated_rect.angle-=90;
            }
            else{
                rotated_rect.angle+=90;
            }
        }
        else{
            result.second.halfLength = rotated_rect.size.height/2; //NVM THIS ///THEY ARE SWAPPED IN OPENCV DO NOT TOUCH
            result.second.halfWidth =rotated_rect.size.width/2;
        }        
    }
    result.second.pose.p=b2Vec2(rotated_rect.center.x, rotated_rect.center.y);
    float angle_rad=rotated_rect.angle*DEG_TO_RAD_K;
    result.second.pose.q.Set(angle_rad);
    result.second.pose.q.Set(atan(result.second.pose.q.s/result.second.pose.q.c));
    result.first=true;
    return result;
}