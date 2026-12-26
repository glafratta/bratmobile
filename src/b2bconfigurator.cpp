#include "b2bconfigurator.h"

bool B2BConfigurator::closeVertex(std::set<vertexDescriptor> & closed, vertexDescriptor v){
	int MAX_OUT=5;
	if (transitionSystem[v].isTurning()){MAX_OUT=2;}
	std::vector<Direction> directions={UNDEFINED};
	clearvoyance.setRoot(v);
	if (getExploredDirections(v, directions).size()>=MAX_OUT){
		closed.emplace(v);
		return true;
	}
	return false;

}


float B2BConfigurator::customSimulationStep(vertexDescriptor v){
	return BOX2DRANGE;
}

void B2BConfigurator::backtrack(std::vector <vertexDescriptor>& evaluation_q, std::vector <vertexDescriptor>&priority_q, std::set<vertexDescriptor>& closed, std::vector <vertexDescriptor>& plan_prov, vertexDescriptor module_src, vertexDescriptor startRecycle){
	AttentiveConfigurator::backtrack(evaluation_q, priority_q, closed, plan_prov, module_src, startRecycle);
	for (ClearVoyance::DisturbanceLookahead & dl: clearvoyance.getLookaheads()){
		addToPriorityQueue(dl.source, priority_q, closed);
	}
}

bool B2BConfigurator::attentionWindowOverlaps(const Disturbance & Di,const State & q, b2World & world, const Disturbance & focus){
	Task task(Di, DEFAULT, q.endPose, true);
	Robot robot(&world);
	robot.body()->SetTransform(task.getStart().p, task.getStart().q.GetAngle());
	b2AABB box =worldBuilder->makeRobotSensor(robot.body(), focus);
	b2Fixture *sensor =GetSensor(robot.body());
	bool overlap=overlaps(robot.body(), &Di) && sensor;
	world_cleanup(world);
	return overlap;

}

int B2BConfigurator::visitedEdgeCount(const std::vector <edgeDescriptor>& es){
	int count=0;
	for (const edgeDescriptor& e: es){
		if (transitionSystem[e].it_observed==iteration){
			count++;
		}
	}
	return count;
}


int B2BConfigurator::minimumEdgesForClearvoyance(Direction direction){
	if (isTurning(direction)){
		return 1; //if turning, only one edge is needed to be visited
	}
	return 3; //if not turning, at least two edges are needed to be visited
}




Disturbance B2BConfigurator::getDisturbance(TransitionSystem&g,vertexDescriptor v, b2World & world, const Direction& dir, const b2Transform& start){
	b2Transform invmul=b2help::InvMul(start,g[v].endPose);
	if (!g[v].Dn.isValid() ){
		std::vector <edgeDescriptor> in=inEdges(v);
		std::vector <edgeDescriptor> out=gt::outEdges(g, v, UNDEFINED);
		std::pair <bool,edgeDescriptor> visited= gt::visitedEdge(in,g, v);	
		Disturbance CVDi=clearvoyance.query(v);
		bool notClearVoyance=visitedEdgeCount(out)<minimumEdgesForClearvoyance(g[v].direction);
		if ((visited.first)||out.empty()){ //if edges have not been expanded OR if they were expanded in previous iteration
			if (g[v].Di.isValid() && g[v].Di.getAffIndex()==AVOID && (g[v].direction!=dir || (g[v].isTurning() && isTurning(dir)))){ //if Di is valid and not the same direction as the vertex || (g[v].isTurning() && isTurning(dir))
				Disturbance Di= g[v].Di;
				if (attentionWindowOverlaps(Di, g[v], world, controlGoal.get_disturbance())){
					Di.bf.pose=b2Mul(invmul, Di.bf.pose); //DISTURBANCE FORWARD PROP
					return Di;
				}
			}
			if (std::pair <bool, edgeDescriptor> visitedDefault=gt::visitedEdge(gt::outEdges(g, v, DEFAULT), g, v); visitedDefault.first && (g[v].isTurning() && isTurning(dir))){
				if (visitedDefault.first && g[visitedDefault.second.m_target].outcome==simResult::crashed){
					return g[visitedDefault.second.m_target].Dn;
				}
			} //if the vertex has been visited in the default direction

			//check if Di was eliminated
			return controlGoal.get_disturbance();
		} 
		else if ( CVDi.isValid()){ //if the configurator made a mental note to remmeber a disturbance
			CVDi.bf.pose= b2Mul(invmul, CVDi.bf.pose); //DISTURBANCE BACK-AND-ACROSS PROP
			return CVDi;
		} 
		else  if (v==MOVING_VERTEX){
			return g[v].Di;
		}
	}
	Disturbance Dn= g[v].Dn;
	Dn.bf.pose=b2Mul(invmul, Dn.bf.pose);
	return Dn;
}


std::vector<vertexDescriptor> B2BConfigurator::explorer(vertexDescriptor v, TransitionSystem& g, b2World & w){
	std::vector<vertexDescriptor>plan_prov=FocusedConfigurator::explorer(v, g, w);
	clearvoyance.reset();
	return plan_prov;
}

simResult B2BConfigurator::simulate(Task  t, b2World & w, vertexDescriptor v){ //State& state, State src,
	simResult result;
	float remaining=remainingSimulationTime();
	Disturbance focus=controlGoal.get_disturbance();
	if (Disturbance maybeFocus=clearvoyance.query(v); maybeFocus.isValid()){//&& isTurning(t.get_direction())==transitionSystem[v].isTurning()
		maybeFocus.set_affordance(PURSUE);
		focus=maybeFocus;
		maybeFocus.bf.attention=true;
		worldBuilder->makeBody(w, maybeFocus.bf); //add hindsight disturbance to the world even if it doesn't overlap with the task scope
		clearvoyance.pop(v);
	}
	Robot robot=makeRobot(w, t);
	worldBuilder->add_body_count();
	simulatedTasks++;
	result =t.bumping_that(w, iteration, robot.body(), remaining); //default start from 0
	//approximate angle to avoid rounding errors
	result.endPose.q.Set(approximate_angle(result.endPose.q.GetAngle(), t.get_direction(), result.resultCode));
	return result;
}

void B2BConfigurator::applyTransitionMatrix(vertexDescriptor v0, Direction d, bool ended, vertexDescriptor src, std::vector<vertexDescriptor>& plan_prov){
	applyTransitionMatrix(v0, d, ended, src, plan_prov);
	if (v0!=src){
		addOptionsInHindsight(v0, clearvoyance.getRoot(), src);
	}
}

void B2BConfigurator::addOptionsInHindsight(vertexDescriptor v, vertexDescriptor v0, vertexDescriptor v1){
	if (!transitionSystem[v1].isTurning() && transitionSystem[v0].isTurning() && transitionSystem[v1].outcome==simResult::crashed){ //
		transitionSystem[v].options.push_back(DEFAULT);
		clearvoyance.add(v, transitionSystem[v1].Dn);
		clearvoyance.add(v0, transitionSystem[v1].Dn);
	}

}

bool B2BConfigurator::ClearVoyance::add(vertexDescriptor v, const Disturbance &d){
	bool result=false;
	if (d.getAffIndex()==NONE){
		return result;
	}
	auto vIt=std::find_if(lookaheads.begin(), lookaheads.end(), [&](const DisturbanceLookahead & dl){return dl.source==v;});
	if (vIt==lookaheads.end()){
		lookaheads.emplace_back(ClearVoyance::DisturbanceLookahead(v, d));
		result=true;
	}
	else if (std::find_if(vIt->disturbances.begin(), vIt->disturbances.end(), [&](const Disturbance & dd){return !(dd==d);})!=vIt->disturbances.end()){
		vIt->disturbances.push_back(d); //update disturbance
		result=true;
	}
	return result;

}

Disturbance B2BConfigurator::ClearVoyance::query(vertexDescriptor v){
	auto vIt=std::find_if(lookaheads.begin(), lookaheads.end(), [&](const DisturbanceLookahead & dl){return dl.source==v;});
	if (vIt!=lookaheads.end()){
		if (!vIt->disturbances.empty()){
			return *(vIt->disturbances.begin()); //return the last disturbance
		}
	}
	return Disturbance();
}

void B2BConfigurator::ClearVoyance::pop(vertexDescriptor v){
	auto vIt=std::find_if(lookaheads.begin(), lookaheads.end(), [&](const DisturbanceLookahead & dl){return dl.source==v;});
	if (vIt!=lookaheads.end()){
		if (!vIt->disturbances.empty()){
			vIt->disturbances.erase(vIt->disturbances.begin());
		}
		else{
			lookaheads.erase(vIt); //erase the lookahead if no disturbances leftS
		}
	}
}

