/*=================================================================
 *
 * planner.cpp
 *
 *=================================================================*/
#include "../include/Planner.hpp"
#include <cstdint>
#include <math.h>
#include <stdexcept>
#include <cmath>
#include <chrono>
#include <iostream>
#include <ranges>
#include <algorithm>

#define GETMAPINDEX(X, Y, XSIZE, YSIZE) ((Y-1)*XSIZE + (X-1))

#if !defined(MAX)
#define	MAX(A, B)	((A) > (B) ? (A) : (B))
#endif

#if !defined(MIN)
#define	MIN(A, B)	((A) < (B) ? (A) : (B))
#endif

#define NUMOFDIRS 8

#ifdef PLANNER_ENABLE_DEBUG_LOGGING
#define PLANNER_DEBUG_LOG(MSG) do { std::clog << "[planner] " << MSG << '\n'; } while(false)
#else
#define PLANNER_DEBUG_LOG(MSG) do {} while(false)
#endif
#ifdef PLANNER_ENABLE_LOGGING
#define PLANNER_LOG(MSG) do { std::clog << "[planner] " << MSG << '\n'; } while(false)
#else
#define PLANNER_LOG(MSG) do {} while(false)
#endif

#ifdef PLANNER_ENABLE_PROFILING
#define PLANNER_PROFILE(MSG) do { std::clog << "[planner profile] " << MSG << '\n'; } while(false)
#else
#define PLANNER_PROFILE(MSG) do {} while(false)
#endif

using Clock = std::chrono::steady_clock;

Planner::Planner(int* map, int collision_thresh, int x_size, int y_size, int* target_traj, int target_steps):m_map(map),
    m_collisionThreshold(collision_thresh),
    m_mapXSize(x_size),
    m_mapYSize(y_size),
    m_targetTraj(target_traj),
    m_targetSteps(target_steps)
    {
        if(map == nullptr || target_traj == nullptr){
            throw std::invalid_argument("map cannot be a null argument");
        }
        deltaX = {-1, -1, -1,  0,  0,  1, 1, 1};
        deltaY = {-1,  0,  1, -1,  1, -1, 0, 1};
        m_nodesVector.resize(m_mapXSize*m_mapYSize);
        PLANNER_LOG("initialized map=" << m_mapXSize << "x" << m_mapYSize
                    << " nodes=" << m_nodesVector.size()
                    << " collision_threshold=" << m_collisionThreshold
                    << " target_steps=" << m_targetSteps);
    }

float Planner::distanceTo(const Node& a, const Node& b){
    return std::hypotf(a.position.x - b.position.x, a.position.y - b.position.y);
}

float Planner::distanceTo(const Coord& a, const Coord& b){
    return std::hypotf(a.x - b.x, a.y - b.y);
}

Planner::Node& Planner::getNodeFromCoord(const Coord& position){
    if(!mapBoundsCheck(position)){
        PLANNER_LOG("getNodeFromCoord out of bounds pos=(" << position.x << "," << position.y << ")");
        throw std::invalid_argument("getNodeFromCoord() called from out of bounds");
    }
    return m_nodesVector.at(GETMAPINDEX(position.x, position.y, m_mapXSize, m_mapYSize));
}

void Planner::resetSearch(){
    m_nodesVector.assign(m_mapXSize * m_mapYSize, Node{});
    m_openNodes = {};
}

Planner::Node& Planner::createNode(const Coord& position, const Node& goal){
    Node& newNode = m_nodesVector.at(GETMAPINDEX(position.x, position.y, m_mapXSize, m_mapYSize));
    if(newNode.isInitialized == true){
        PLANNER_DEBUG_LOG("reused node pos=(" << position.x << "," << position.y << ")"
                    << " g=" << newNode.g
                    << " h=" << newNode.h
                    << " f=" << newNode.cost());
        return newNode;
    }
    newNode.position.x = position.x;
    newNode.position.y = position.y;
    newNode.h = distanceTo(newNode, goal);
    newNode.isInitialized = true;
    PLANNER_DEBUG_LOG("created node pos=(" << position.x << "," << position.y << ")"
                << " g=" << newNode.g
                << " h=" << newNode.h
                << " f=" << newNode.cost());
    return newNode;
}

Planner::Node& Planner::createNode(const Coord& position, const Coord& goal){
    Node& newNode = m_nodesVector.at(GETMAPINDEX(position.x, position.y, m_mapXSize, m_mapYSize));
    if(newNode.isInitialized == true){
        PLANNER_DEBUG_LOG("reused node pos=(" << position.x << "," << position.y << ")"
                    << " g=" << newNode.g
                    << " h=" << newNode.h
                    << " f=" << newNode.cost());
        return newNode;
    }
    newNode.position.x = position.x;
    newNode.position.y = position.y;
    newNode.h = distanceTo(position, goal);
    newNode.isInitialized = true;
    PLANNER_DEBUG_LOG("created node pos=(" << position.x << "," << position.y << ")"
                << " g=" << newNode.g
                << " h=" << newNode.h
                << " f=" << newNode.cost());
    return newNode;
}

bool Planner::mapBoundsCheck(const Coord& position){
    return (position.x >= 1) && (position.x <= m_mapXSize) && (position.y >= 1) && (position.y <= m_mapYSize);
}

bool Planner::nodeCostCheck(const Coord& position){
    if(!mapBoundsCheck(position)){
        PLANNER_LOG("nodeCostCheck out of bounds pos=(" << position.x << "," << position.y << ")");
        throw std::invalid_argument("nodeCostCheck() called from out of bounds");
    }
    return m_map[GETMAPINDEX(position.x, position.y, m_mapXSize, m_mapYSize)] < m_collisionThreshold;
}

void Planner::exploreOpenNode(const Coord& goalPose){
    Node currentNode = m_openNodes.top();
    m_openNodes.pop(); // remove this node as it is explored.
    PLANNER_DEBUG_LOG("expand pos=(" << currentNode.position.x << "," << currentNode.position.y << ")"
                << " g=" << currentNode.g
                << " h=" << currentNode.h
                << " f=" << currentNode.cost()
                << " open_remaining=" << m_openNodes.size());
    for(size_t index = 0; index < deltaX.size(); index++){

        Coord neighborPos{currentNode.position.x + deltaX[index],
                           currentNode.position.y + deltaY[index]};

        if (!mapBoundsCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=out_of_bounds");
            continue;
        }
        if (!nodeCostCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=collision"
                        << " map_cost=" << m_map[GETMAPINDEX(neighborPos.x, neighborPos.y, m_mapXSize, m_mapYSize)]);
            continue;
        }

        Node& neighborNode = createNode(neighborPos, goalPose);
        // float candidateG = currentNode.g + 1  + m_map[GETMAPINDEX(neighborPos.x, neighborPos.y, m_mapXSize, m_mapYSize)];
        float candidateG = currentNode.g + 1;
        if (neighborNode.g > candidateG){
            PLANNER_DEBUG_LOG("  improve neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ")"
                        << " old_g=" << neighborNode.g
                        << " new_g=" << candidateG
                        << " parent=(" << currentNode.position.x << "," << currentNode.position.y << ")");
            neighborNode.parent = currentNode.position;
            neighborNode.g = candidateG;
            m_openNodes.push(neighborNode);
            PLANNER_DEBUG_LOG("  push neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ")"
                        << " f=" << neighborNode.cost()
                        << " open_size=" << m_openNodes.size());
        } else {
            PLANNER_DEBUG_LOG("  keep neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ")"
                        << " current_g=" << neighborNode.g
                        << " candidate_g=" << candidateG);
        }
    }
}

Planner::PathResult Planner::returnBestPath(const Node& start, const Node& goal, int curr_time){
    Planner::PathResult bestPath{};
    Node currentNode = createNode(goal.position, goal);
    bestPath.cachedPath.push_back(currentNode.position);
    bestPath.cachedPathStartTime = curr_time;
    PLANNER_LOG("backtrack from goal=(" << goal.position.x << "," << goal.position.y << ")"
                << " first_parent=(" << goal.parent.x << "," << goal.parent.y << ")");
    while(currentNode.parent != start.position){

        PLANNER_DEBUG_LOG("  backtrack node=(" << currentNode.position.x << "," << currentNode.position.y << ")"
                    << " parent=(" << currentNode.parent.x << "," << currentNode.parent.y << ")");
        currentNode = createNode(currentNode.parent, goal);
        bestPath.cachedPath.push_back(currentNode.position);
    }
    PLANNER_LOG("next step=(" << currentNode.position.x << "," << currentNode.position.y << ")");
    // reverse path so that cached path = [start, ..., goal]
    std::reverse(bestPath.cachedPath.begin(), bestPath.cachedPath.end());
    bestPath.pathTime = static_cast<int>(bestPath.cachedPath.size());
    return bestPath;

}

Planner::Coord Planner::computeGoalCoordinate(int curr_time, int lookAhead){
    Coord goalCoordinate;
    int mapIndex = std::min(m_targetSteps-1, (curr_time+lookAhead));
    goalCoordinate.x = m_targetTraj[mapIndex];
    goalCoordinate.y = m_targetTraj[mapIndex + m_targetSteps];
    PLANNER_LOG("goal lookup curr_time=" << curr_time
                << " look_ahead=" << lookAhead
                << " target_index=" << mapIndex
                << " goal=(" << goalCoordinate.x << "," << goalCoordinate.y << ")");
    return goalCoordinate;
}

int Planner::getLeastTimeToTarget(const Coord& start, const Coord& goal){
    int dx = std::abs(goal.x - start.x);
    int dy = std::abs(goal.y - start.y);
    return std::max(dx, dy); //chebyshev distance
}

void Planner::ComputeAction(
    int robotposeX,
    int robotposeY,
    int targetposeX,
    int targetposeY,
    int curr_time,
    int* action_ptr,
    int lookAhead)
{
    const auto totalStart = Clock::now();
    if(m_targetCaught){
        int pathIndex = curr_time - m_bestPath.cachedPathStartTime;
        if(pathIndex >= 0 && pathIndex < static_cast<int>(m_bestPath.cachedPath.size())){
            action_ptr[0] = m_bestPath.cachedPath.at(pathIndex).x;
            action_ptr[1] = m_bestPath.cachedPath.at(pathIndex).y;
            PLANNER_LOG("selected action=(" << action_ptr[0] << "," << action_ptr[1] << ")"
                            << " robot=(" << robotposeX << "," << robotposeY << ")"
                            << " target=(" << targetposeX << "," << targetposeY << ")"
                            << " cachedPathStartTime= " << m_bestPath.cachedPathStartTime
                            << " current time= " << curr_time
                            << " pathIndex= " << pathIndex
                            << " cachedPathSize= " << m_bestPath.cachedPath.size());
            return;
        }

        PLANNER_LOG("cached path exhausted robot=(" << robotposeX << "," << robotposeY << ")"
                    << " target=(" << targetposeX << "," << targetposeY << ")"
                    << " cachedPathStartTime= " << m_bestPath.cachedPathStartTime
                    << " current time= " << curr_time
                    << " pathIndex= " << pathIndex
                    << " cachedPathSize= " << m_bestPath.cachedPath.size()
                    << "; invariant violation");
        throw std::logic_error("Cached path index is out of range.");
    }
    const auto resetStart = Clock::now();
    resetSearch();
    const auto resetEnd = Clock::now();

    long long totalSearchUs = 0;
    long long totalBacktrackUs = 0;
    std::size_t totalExpandedNodes = 0;
    int candidatesChecked = 0;
    bool selectedAction = false;
    int leastTimeToTarget = getLeastTimeToTarget(Coord{robotposeX, robotposeY}, Coord{targetposeX, targetposeY});
    int minimumTimeToTarget = (leastTimeToTarget + 1) / 2;
    int coarseFutureTimeStep = 10;
    int futureTimeStep = coarseFutureTimeStep;
    int firstFutureTime = curr_time + minimumTimeToTarget;
    int future_time = firstFutureTime;
    bool refining = false;
    PLANNER_LOG("minimum time estimate robot=(" << robotposeX << "," << robotposeY << ")"
                << " target=(" << targetposeX << "," << targetposeY << ")"
                << " chebyshev_distance=" << leastTimeToTarget
                << " min_meeting_time=" << minimumTimeToTarget);
    while(future_time < m_targetSteps){

        Coord goalPose = computeGoalCoordinate(future_time, 0);
        
        PLANNER_LOG("ComputeAction start robot=(" << robotposeX << "," << robotposeY << ")"
                    << " target=(" << targetposeX << "," << targetposeY << ")"
                    << " goal=(" << goalPose.x << "," << goalPose.y << ")"
                    << " curr_time=" << curr_time);

        Node& goal = createNode(goalPose, goalPose);
        Node& start = createNode(Coord{robotposeX, robotposeY}, goal);
        start.g = 0;
        PLANNER_LOG("start node g set to 0 pos=(" << start.position.x << "," << start.position.y << ")");

        m_openNodes.push(start);
        PLANNER_LOG("push start open_size=" << m_openNodes.size());

        std::size_t expandedNodes = 0;
        const auto searchStart = Clock::now();
        while(!m_openNodes.empty() && m_openNodes.top() != goal){
            exploreOpenNode(goalPose);
            ++expandedNodes;
        }
        const auto searchEnd = Clock::now();
        totalSearchUs += std::chrono::duration_cast<std::chrono::microseconds>(searchEnd - searchStart).count();
        totalExpandedNodes += expandedNodes;
        ++candidatesChecked;

        if(m_openNodes.empty()){
            PLANNER_LOG("goal unreachable for future_time=" << future_time
                        << " expanded=" << expandedNodes);
            resetSearch();
            future_time += futureTimeStep;
            continue;
        }

        PLANNER_LOG("goal reached top=(" << m_openNodes.top().position.x << "," << m_openNodes.top().position.y << ")"
                    << " open_size=" << m_openNodes.size());

        const auto backtrackStart = Clock::now();
        PathResult bestPath = returnBestPath(start, goal, curr_time);
        const auto backtrackEnd = Clock::now();
        totalBacktrackUs += std::chrono::duration_cast<std::chrono::microseconds>(backtrackEnd - backtrackStart).count();

        PLANNER_LOG("candidate future_time=" << future_time
                    << " available_time=" << future_time - curr_time
                    << " path_time=" << bestPath.pathTime);
        if(bestPath.pathTime <= future_time - curr_time){
            if(!refining){
                int coarseHitTime = future_time;
                future_time = std::max(firstFutureTime, coarseHitTime - (coarseFutureTimeStep - 1));
                futureTimeStep = 1;
                refining = true;
                PLANNER_LOG("coarse feasible time=" << coarseHitTime
                            << "; refining from future_time=" << future_time);
                resetSearch();
                continue;
            }

            int availableTime = future_time - curr_time;
            while(static_cast<int>(bestPath.cachedPath.size()) < availableTime){
                bestPath.cachedPath.push_back(goalPose);
            }
            bestPath.pathTime = static_cast<int>(bestPath.cachedPath.size());
            robotposeX = bestPath.cachedPath[0].x; // index 0 has the start + 1 position
            robotposeY = bestPath.cachedPath[0].y; // index 0 has the start + 1 position
            action_ptr[0] = robotposeX;
            action_ptr[1] = robotposeY;
            selectedAction = true;
            PLANNER_LOG("selected action=(" << action_ptr[0] << "," << action_ptr[1] << ")"
                        << " intercept_time=" << future_time);
            m_bestPath = bestPath;
            m_targetCaught = true;
            break;
        }

        resetSearch();
        future_time += futureTimeStep;
    }

    if(!selectedAction){
        action_ptr[0] = robotposeX;
        action_ptr[1] = robotposeY;
        PLANNER_LOG("no feasible intercept found; selected action=(" << action_ptr[0] << "," << action_ptr[1] << ")");
        throw std::logic_error("No path found.");
    }

    const auto totalEnd = Clock::now();
    const auto resetUs = std::chrono::duration_cast<std::chrono::microseconds>(resetEnd - resetStart).count();
    const auto totalUs = std::chrono::duration_cast<std::chrono::microseconds>(totalEnd - totalStart).count();
    PLANNER_PROFILE("time=" << curr_time
                    << " reset_us=" << resetUs
                    << " search_us=" << totalSearchUs
                    << " backtrack_us=" << totalBacktrackUs
                    << " total_us=" << totalUs
                    << " expanded=" << totalExpandedNodes
                    << " candidates=" << candidatesChecked);
    
    return;
}
