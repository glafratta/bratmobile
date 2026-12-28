#include "worldbuilder.h"

void WorldBuilder::object_dump(){
    char name[50];
    sprintf(name, "/tmp/objectdump%04i.txt", iteration);
    FILE *f=fopen(name, "w");
    for (auto & bf: world_objects){
        for (auto v: bf.vertices()){
            fprintf(f, "%.3f\t%.3f\n", v.x, v.y);
        }
    }
    fclose(f);
}

void WorldBuilder::bodies_dump(b2World & w){
    if (DEBUG){
    FILE *file;
    sprintf(bodyFile, "/tmp/bodies%03i.txt",iteration);
    file = fopen(bodyFile, "a+");
    for (b2Body * b = w.GetBodyList(); b!=NULL; b= b->GetNext()){
        fprintf(file, "%f\t%f\n", b->GetPosition().x, b->GetPosition().y);
    }
    fclose(file);
    }
}

std::pair<Pointf, Pointf> WorldBuilder::bounds(Direction d, b2Transform start, float boxLength, float halfWindowWidth, std::vector <Pointf> *_bounds){
    std::pair <Pointf, Pointf>result;
    std::vector <Pointf> bds;
    if (d ==LEFT || d==RIGHT){
        boxLength =ROBOT_HALFWIDTH -ROBOT_BOX_OFFSET_X; //og 16 cm
        result.first =Pointf(start.p.x-boxLength, start.p.y-boxLength);
        result.second =Pointf(start.p.x+boxLength, start.p.y+boxLength);
        bds.push_back(result.first);
        bds.push_back(result.second);
        bds.push_back(Pointf(start.p.x+boxLength, start.p.y-boxLength));
        bds.push_back(Pointf(start.p.x-boxLength, start.p.y+boxLength));
    }
    else{
        Pointf positionVector, radiusVector, maxFromStart, top, bottom; 
        radiusVector = Polar2f(boxLength, start.q.GetAngle());
        maxFromStart = Pointf(start.p.x, start.p.y) + radiusVector;
        //FIND THE BOUNDS OF THE BOX
        b2Vec2 unitPerpR(-sin(start.q.GetAngle()), cos(start.q.GetAngle()));
        b2Vec2 unitPerpL(sin(start.q.GetAngle()), -cos(start.q.GetAngle()));
        bds.push_back(Pointf(start.p.x, start.p.y)+Pointf(unitPerpL.x *halfWindowWidth, unitPerpL.y*halfWindowWidth));
        bds.push_back(Pointf(start.p.x, start.p.y)+Pointf(unitPerpR.x *halfWindowWidth, unitPerpR.y*halfWindowWidth));
        bds.push_back(maxFromStart+Pointf(unitPerpL.x *halfWindowWidth, unitPerpL.y*halfWindowWidth)); 
        bds.push_back(maxFromStart+Pointf(unitPerpR.x *halfWindowWidth, unitPerpR.y*halfWindowWidth));
        CompareY compareY;
        std::sort(bds.begin(), bds.end(), compareY); //sort bottom to top
        result.first = bds[0]; //bottom 
        result.second = bds[3]; //top  
    }
    if (_bounds!=NULL){ //for debug
        *_bounds=bds;
    }
    return result;
    }

b2PolygonShape WorldBuilder::object_filtering_box(float halfWindowWidth, float boxLength, b2Transform start, Direction d){
    b2PolygonShape box;
    b2Vec2 centroid(0,0);
    if (d ==LEFT || d==RIGHT){
        halfWindowWidth =ROBOT_HALFWIDTH -ROBOT_BOX_OFFSET_X; //og 16 cm
        boxLength=halfWindowWidth*2;
    }
    else{
        centroid.x=boxLength/2;
    }
    box.SetAsBox(boxLength/2, halfWindowWidth, centroid, 0); //this  allows to filter out objects irrelevant to this task (i.e. collision unlikely assumint they're static)
    return box;
}




std::vector <std::vector<cv::Point2f>> WorldBuilder::kmeans_clusters( std::vector <cv::Point2f> points,std::vector <cv::Point2f> &centers){
    
    const int MAX_CLUSTERS=3, attempts =3, flags=cv::KMEANS_PP_CENTERS;
    cv::Mat bestLabels;
    cv::TermCriteria termCriteria(cv::TermCriteria::EPS+cv::TermCriteria::COUNT, 10, 1.0);
    cv::kmeans(points, MAX_CLUSTERS, bestLabels, termCriteria, attempts, flags, centers);
    std::vector <std::vector<cv::Point2f>>result(centers.size());

    for (int i=0; i<bestLabels.rows; i++){ //bestlabel[i] gives the index
            auto index=bestLabels.at<int>(i, 0);
            result[index].push_back(points[i]);
    }
    return result;
}


std::vector <std::vector<cv::Point2f>> WorldBuilder::partition_clusters( std::vector <cv::Point2f> points){
    struct Dist{ //define predicate
        bool operator()(const cv::Point2f& p1, const cv::Point2f& p2){
            float x_2=std::pow(p1.x-p2.x,2);
            float y_2=std::pow(p1.y-p2.y,2);
            return std::sqrt(x_2 +y_2)<.05;
        }
    }dist;
    std::vector <int> labels;
    cv::partition(points, labels, dist);
    int n_clusters= *(std::max_element(labels.begin(), labels.end())) +1;
    std::vector <std::vector<cv::Point2f>>result(n_clusters);
    for (int i=0; i<points.size(); i++){ //bestlabel[i] gives the index
        int label=labels[i];
        result[label].push_back(points[i]);
    }
    return result;
}

std::vector <BodyFeatures> WorldBuilder::processData(const CoordinateContainer& points, const b2Transform& start){
    std::vector <BodyFeatures> result;
    std::vector <Pointf> ptset= set2vec(points);
    std::pair<bool,BodyFeatures> feature= bounding_box(ptset);
    if (feature.first){
        feature.second.pose.q.Set(start.q.GetAngle());
        result.push_back(feature.second);
    }
    return result;
}

std::vector <BodyFeatures> WorldBuilder::cluster_data( const CoordinateContainer & pts, const b2Transform& start, CLUSTERING clustering){
    std::vector <BodyFeatures> result;
    std::vector <cv::Point2f> points, centers;
    for (const Pointf & p:pts){
        points.push_back(cv::Point2f(float(p.x), float(p.y)));
    }
    std::vector<std::vector<cv::Point2f>> clusters;
    if (clustering==KMEANS){
        clusters=kmeans_clusters(points, centers);
    }
    else if (clustering==PARTITION){
        clusters=partition_clusters(points);
    }
    for (int c=0; c<clusters.size(); c++){
        if (std::pair<bool,BodyFeatures>feature=bounding_rotated_box(clusters[c]); feature.first){
            result.push_back(feature.second);
        }
    }
    return result;

}

b2Body* WorldBuilder::makeBody(b2World&w, const BodyFeatures& features){
	b2Body * body;
	b2BodyDef bodyDef;
	b2FixtureDef fixtureDef;
	bodyDef.type = features.bodyType;	
    bodyDef.position.Set(features.pose.p.x, features.pose.p.y);
    bodyDef.angle=features.pose.q.GetAngle(); 
	body = w.CreateBody(&bodyDef);
    switch(features.shape){
        case b2Shape::e_polygon: {
            b2PolygonShape fixture; 
            fixtureDef.shape = &fixture;             
            fixture.SetAsBox(features.halfWidth, features.halfLength); 
            body->CreateFixture(fixtureDef.shape, features.shift);
            break;
        }
        default:
        throw std::invalid_argument("not a valid shape\n");break;
    }
    if (features.attention){
        body->GetUserData().pointer=reinterpret_cast<uintptr_t>(DISTURBANCE_FLAG);
    }

	bodies++;
    return body;
}

std::pair <CoordinateContainer, bool> WorldBuilder::salientPoints(b2Transform start, const CoordinateContainer &current, std::pair<Pointf, Pointf> bt){
    std::pair <CoordinateContainer, bool> result(CoordinateContainer(), 0);
    float qBottomH=0, qTopH=0, qBottomP=0, qTopP=0, mHead=0, mPerp=0, ceilingY=0, floorY=0, frontX=0, backX=0;
    if (sin(start.q.GetAngle())!=0 && cos(start.q.GetAngle())!=0){
        //FIND PARAMETERS OF THE LINES CONNECTING THE a
        mHead = sin(start.q.GetAngle())/cos(start.q.GetAngle()); //slope of heading direction
        mPerp = -1/mHead;
        qBottomH = bt.first.y - mHead*bt.first.x;
        qTopH = bt.second.y - mHead*bt.second.x;
        qBottomP = bt.first.y -mPerp*bt.first.x;
        qTopP = bt.second.y - mPerp*bt.second.x;
        for (Pointf p: current){
            ceilingY = mHead*p.x +qTopH;
			floorY = mHead*p.x+qBottomH;
			float frontY= mPerp*p.x+qBottomP;
			float backY = mPerp*p.x+qTopP;
            if (p.y >=floorY && p.y<=ceilingY && p.y >=frontY && p.y<=backY){
                result.first.insert(p);
            }
        }

    }
    else{
        ceilingY = std::max(bt.second.y, bt.first.y); 
        floorY = std::min(bt.second.y, bt.first.y); 
        frontX = std::min(bt.second.x, bt.first.x);
        backX = std::max(bt.second.x, bt.first.x);
        for (Pointf p: current){
            if (p.y >=floorY && p.y<=ceilingY && p.x >=frontX && p.x<=backX){
                result.first.insert(p);
            }  
        }
    }
    return result;
}


std::vector <BodyFeatures> WorldBuilder::getFeatures(const CoordinateContainer & current, b2Transform start, CLUSTERING clustering){
    std::vector <BodyFeatures> features;
    if (current.empty()){
        return features;
    }
    if (clustering==BOX){
        features =processData(current, start);
    }
    else{
        features=cluster_data(current, start,clustering);
    }
    return features;
}




 void WorldBuilder::buildWorld(b2World& world, b2Transform start, Direction d, Disturbance disturbance, float halfWindowWidth, CLUSTERING clustering, Task * task){
    float boxLength=simulationStep-ROBOT_BOX_OFFSET_X;
    std::vector <cv::Point2f> points_to_track, *pointer_to_track;
    if (NULL!=task){
        pointer_to_track=&points_to_track;
    }
    bool has_D=false;
    if (disturbance.affordance==AVOID && d==DEFAULT){
        std::vector <b2Vec2> d_vertices=disturbance.vertices();
        for (b2Vec2 &v: d_vertices){
            v=v-start.p; //get distance of each vertex of disturbance from start of task
        }
        auto maxx_it= std::max_element(d_vertices.begin(), d_vertices.end(), CompareX());
        float maxx= maxx_it.base()->x; //furthest D vertex from robot
        boxLength=ROBOT_HALFLENGTH*2-ROBOT_BOX_OFFSET_X+maxx;
    }
    b2PolygonShape filter_box=object_filtering_box(halfWindowWidth, boxLength,start, d);
    for (BodyFeatures f: world_objects){
        b2PolygonShape feature_shape;
        feature_shape.SetAsBox(f.halfWidth, f.halfLength);
        if (b2TestOverlap(&filter_box, 0, &feature_shape, 0, start, f.pose)){
            makeBody(world, f);
        }
    }
    int _count=world.GetBodyCount();
	bodies_dump(world);
}

bool WorldBuilder::checkDisturbance(Pointf p, bool& obStillThere, Task * curr, float range){
    bool result=0;
	if (NULL!=curr){ //
        if (!curr->get_disturbance().valid){
            return result;
        }
        cv::Rect2f rect(curr->get_disturbance().bf.pose.p.x-range, curr->get_disturbance().bf.pose.p.y+range, range*2, range*2);
		if (p.inside(rect)){
			obStillThere =1;
            result =1;
		}
	}
    return result;
}

b2Vec2 averagePoint(const CoordinateContainer & c, Disturbance & d, float rad = 0.025){
    b2Vec2 result(0,0), centroid(0,0);
    for (const Pointf & p: c){
       centroid.x+=p.x;
       centroid.y +=p.y; 
    }
    centroid.x/=c.size();
    centroid.y/=c.size();
    result = d.bf.pose.p- centroid;
    d.bf.pose.p = centroid;
    return result;
}


// b2Body * WorldBuilder::get_robot(b2World * world){
//     for (b2Body * b=world->GetBodyList();b; b=b->GetNext()){
//         if (b->GetUserData().pointer==ROBOT_FLAG){
//             return b;
//         }
//     }
//     return NULL;

// }

// b2Fixture * WorldBuilder::get_chassis(b2Body * r){
//     if (r->GetUserData().pointer!=ROBOT_FLAG){
//         return NULL;
//     }
//     for (b2Fixture * f=r->GetFixtureList(); f; f=f->GetNext()){
//         if (!f->IsSensor()){
//             return f;
//         }
//     }
//     return NULL;

// }

b2AABB WorldBuilder::makeRobotSensor(b2Body* const robotBody, const Disturbance & focus)const{
	b2AABB result;
    if (!focus.valid){
        return result;
    }
	b2PolygonShape * poly_robo=(b2PolygonShape*)robotBody->GetFixtureList()->GetShape();
    std::vector <b2Vec2> robot_vertices=arrayToVec(poly_robo->m_vertices, poly_robo->m_count);
    b2PolygonShape shape=sensor_box(robot_vertices,  robotBody->GetTransform(), focus);
    b2Vec2 local_robot=robotBody->GetLocalPoint(robotBody->GetPosition());
	b2FixtureDef fixtureDef;
	fixtureDef.isSensor=true;
	fixtureDef.shape=&shape;
	robotBody->CreateFixture(&fixtureDef);
	shape.ComputeAABB(&result, robotBody->GetTransform(), 0);
	return result;
	
}


std::vector <BodyFeatures>  WorldPointBuilder::getFeatures(const CoordinateContainer & current, b2Transform start, CLUSTERING clustering){
std::vector <BodyFeatures> features;
for (const auto & p: current){
    features.push_back(BodyFeatures(b2Transform(b2Vec2(p.x, p.y), b2Rot(0))));
}
return features;
}

void EverythingBuilder::buildWorld(b2World & w, b2Transform start, Direction d, Disturbance disturbance, float halfWindowWidth, CLUSTERING clustering, Task * task){
    for (const BodyFeatures & bf: world_objects){
        makeBody(w, bf);
    }
    bodies_dump(w);

}

std::vector <BodyFeatures> EveryOtherFeatureBuilder::getFeatures(const CoordinateContainer & current, b2Transform start, CLUSTERING clustering){
std::vector <BodyFeatures> features;
bool toggle=true;
for (const auto & p: current){
    if (toggle){
        features.push_back(BodyFeatures(b2Transform(b2Vec2(p.x, p.y), b2Rot(0))));
    }
    toggle=!toggle;
}
return features;
}

std::vector <BodyFeatures> LaserFocus::getFeatures(const CoordinateContainer & current, b2Transform start, CLUSTERING clustering){
    m_current=current;
    std::vector <BodyFeatures> features;
    return features; //no features
}

void LaserFocus::buildWorld(b2World & w, b2Transform start, Direction d, Disturbance disturbance, float halfWindowWidth, CLUSTERING clustering, Task * task){
    std::vector <BodyFeatures> features;
    std::pair<Pointf, Pointf> bt = bounds(d, start, simulationStep, halfWindowWidth);
    std::pair <CoordinateContainer, bool> salient = salientPoints(start,m_current, bt);
    if (salient.first.empty()){
        return;
    }
    if (clustering==BOX){
        features =processData(salient.first, start);
    }
    else{
        features=cluster_data(salient.first, start,clustering);
    }
    for (const BodyFeatures & bf: features){
        makeBody(w, bf);
    }
    bodies_dump(w);
}

