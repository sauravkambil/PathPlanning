/*=================================================================
 *
 * planner.cpp
 *
 *=================================================================*/
#include "../include/Planner.hpp"
#include <cstdint>
#include <limits>
#include <math.h>
#include <stdexcept>
#include <cmath>
#include <chrono>
#include <fstream>
#include <iostream>
#include <ranges>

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
        deltaX = {-1, -1, -1,  0,  0,  1, 1, 1, 0};
        deltaY = {-1,  0,  1, -1,  1, -1, 0, 1, 0};
        m_nodesVector.resize(m_mapXSize*m_mapYSize);
        PLANNER_LOG("initialized map=" << m_mapXSize << "x" << m_mapYSize
                    << " nodes=" << m_nodesVector.size()
                    << " collision_threshold=" << m_collisionThreshold
                    << " target_steps=" << m_targetSteps);
        m_mapCellCount = static_cast<std::uint64_t>(m_mapXSize) * static_cast<std::uint64_t>(m_mapYSize);
    }

void Planner::setExplorationCaptureEnabled(bool enabled){
    m_explorationCaptureEnabled = enabled;
}

void Planner::writeExplorationCapture(const std::string& outputPath) const{
    std::ofstream output(outputPath);
    if(!output.is_open()){
        throw std::runtime_error("Could not open exploration capture file: " + outputPath);
    }

    output << "expansion_order,state_index,x,y,time,path_cost,estimated_catch_time,parent_index\n";
    for(std::size_t order = 0; order < m_explorationRecords.size(); ++order){
        const ExplorationRecord& record = m_explorationRecords[order];
        output << order << ','
               << record.stateIndex << ','
               << record.x << ','
               << record.y << ','
               << record.time << ','
               << record.pathCost << ','
               << record.estimatedCatchTime << ','
               << record.parentIndex << '\n';
    }

    PLANNER_LOG("wrote " << m_explorationRecords.size()
                << " explored states to " << outputPath);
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


void Planner::exploreOpenStates(){
    OpenEntry entry = m_openStates.top();
    m_openStates.pop(); // remove this entry as it is explored.

    State currentState = m_allStates[entry.stateIndex];

    std::uint64_t currentKey = m_mapCellCount * currentState.time + getMapIndexFromState(currentState);
    
    auto it = m_bestCostForState.find(currentKey);
    
    if(it == m_bestCostForState.end()){
        return;
    } 
    else if(it->second != currentState.pathCost) {
        return;
    }

    if(m_captureCurrentSearch){
        m_explorationRecords.push_back(ExplorationRecord{
            entry.stateIndex,
            currentState.position.x,
            currentState.position.y,
            currentState.time,
            currentState.pathCost,
            entry.estimatedCatchTime,
            currentState.parentIndex
        });
    }

    if(currentState.time < m_targetSteps){
        Coord targetPosition{m_targetTraj[currentState.time], m_targetTraj[currentState.time + m_targetSteps]};

        if(currentState.position == targetPosition){
            if(m_bestGoalStateIndex == -1){
                m_bestGoalStateIndex = entry.stateIndex;
            } else if (currentState.time < m_allStates[m_bestGoalStateIndex].time) {
                m_bestGoalStateIndex = entry.stateIndex;
            } else if (currentState.time == m_allStates[m_bestGoalStateIndex].time && currentState.pathCost < m_allStates[m_bestGoalStateIndex].pathCost) {
                m_bestGoalStateIndex = entry.stateIndex;
            }
        }
    }

    if(m_bestGoalStateIndex != -1 && !m_openStates.empty() && m_openStates.top().estimatedCatchTime > m_allStates[m_bestGoalStateIndex].time){
        m_openStates = {}; // Stop the search
        return;
    }

    int nextTime = currentState.time + 1;

    if(nextTime >= m_targetSteps){
        return;
    }
    
    // expand nodes
    for(size_t index = 0; index < deltaX.size(); index++){

        Coord neighborPos{currentState.position.x + deltaX[index],
                           currentState.position.y + deltaY[index]};

        if (!mapBoundsCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=out_of_bounds");
            continue;
        }
        if (!nodeCostCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=collision"
                        << " map_cost=" << m_map[GETMAPINDEX(neighborPos.x, neighborPos.y, m_mapXSize, m_mapYSize)]);
            continue;
        }

        int transitionCost = m_map[GETMAPINDEX(neighborPos.x, neighborPos.y, m_mapXSize, m_mapYSize)];
        int nextPathCost = currentState.pathCost + transitionCost;

        State neighborState{
            Coord{neighborPos.x, neighborPos.y},
            nextTime,
            nextPathCost,
            entry.stateIndex
        };

        std::uint64_t neighborKey = m_mapCellCount * nextTime + getMapIndexFromState(neighborState);
        auto it = m_bestCostForState.find(neighborKey);
        if(it != m_bestCostForState.end() && it->second <= nextPathCost){
            continue; // no need to expand this node
        }

        int neighborHeuristic = heuristicHelper(neighborState.position, nextTime) ;

        if(neighborHeuristic == std::numeric_limits<int>::max()){
            continue; // neighbor never catches target
        }
        m_allStates.push_back(neighborState); // append candidate state to all states
        int neighborIndex = static_cast<int>(m_allStates.size()) - 1;
        m_bestCostForState[neighborKey] = nextPathCost;
        m_openStates.push(OpenEntry{neighborIndex,  nextTime+neighborHeuristic, nextPathCost, nextTime});
    }
}

Planner::Coord Planner::returnBestNextStep(){

    // if state 0 (start and goal), parentIndex = -1
    if (m_bestGoalStateIndex == 0) {
        return m_allStates[0].position;
    }

    State currentState = m_allStates[m_bestGoalStateIndex];
    PLANNER_LOG("backtrack from goal=(" << currentState.position.x << "," << currentState.position.y << ")"
                << " first_parent=(" << currentState.parentIndex << ")");
    while(currentState.parentIndex != 0){
        currentState = m_allStates[currentState.parentIndex];
    }
    PLANNER_LOG("next step=(" << currentState.position.x << "," << currentState.position.y << ")");
    return currentState.position;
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

int Planner::heuristicHelper(const Coord& candidate, const int candidateTime){
    for(int targetTime = candidateTime; targetTime < m_targetSteps; targetTime++){
        int availableTime = targetTime - candidateTime;
        Coord targetPosition{m_targetTraj[targetTime], m_targetTraj[targetTime + m_targetSteps]};
        int distance = getLeastTimeToTarget(candidate, targetPosition); //Chebyshev Distance

        if(distance <=availableTime){
            return availableTime;
        }
    }
    return std::numeric_limits<int>::max();
}

Planner::Coord Planner::computeFallbackAction(const Coord& currentNode, const int currentTime){
    Coord bestAction{};
    int bestHeuristic = std::numeric_limits<int>::max();
    int bestCellCost = std::numeric_limits<int>::max();
    int candidateTime = currentTime + 1;
    bool foundLegalAction = false;

    for(size_t index = 0; index < deltaX.size(); index++){

        Coord neighborPos{currentNode.x + deltaX[index],
                           currentNode.y + deltaY[index]};

        if (!mapBoundsCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=out_of_bounds");
            continue;
        }
        if (!nodeCostCheck(neighborPos)){
            PLANNER_DEBUG_LOG("  skip neighbor pos=(" << neighborPos.x << "," << neighborPos.y << ") reason=collision"
                        << " map_cost=" << m_map[GETMAPINDEX(neighborPos.x, neighborPos.y, m_mapXSize, m_mapYSize)]);
            continue;
        }

        int heuristic = heuristicHelper(neighborPos, candidateTime);

        int cellCost = m_map[(neighborPos.y-1)*m_mapXSize + neighborPos.x-1];

        if(!foundLegalAction || heuristic < bestHeuristic || (heuristic == bestHeuristic && cellCost < bestCellCost)){
            bestAction = neighborPos;
            bestHeuristic = heuristic;
            bestCellCost = cellCost;
            foundLegalAction = true;
        }
    }
    if(!foundLegalAction){
            throw std::logic_error("No valid action found in heuristic");
        }
    return bestAction;
}

std::uint64_t Planner::getMapIndexFromState(State state){
    return static_cast<std::uint64_t>(GETMAPINDEX(
                                                    state.position.x,
                                                    state.position.y,
                                                    m_mapXSize,
                                                    m_mapYSize));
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
    using Clock = std::chrono::steady_clock;
    const auto totalStart = Clock::now();

    // Max planning duration of 800ms
    const auto planningDuration = std::chrono::milliseconds{80000};

    // Compute a fallback action if planner exceeds 1s.
    Coord fallbackPosition = computeFallbackAction(Coord{robotposeX, robotposeY}, curr_time);

    
    const auto resetStart = Clock::now();
    resetSearch();
    const auto resetEnd = Clock::now();

    State startState{
        Coord{robotposeX, robotposeY},
        curr_time,
        0,
        -1
    };

    m_captureCurrentSearch = m_explorationCaptureEnabled && curr_time == 0;
    if(m_captureCurrentSearch){
        m_explorationRecords.clear();
    }

    m_allStates.clear();
    m_openStates = {};
    m_bestCostForState.clear();

    m_allStates.push_back(startState);
    int startIndex = static_cast<int>(m_allStates.size()) - 1;

    std::uint64_t startCellIndex = getMapIndexFromState(startState);
    
    std::uint64_t startKey = startState.time * m_mapCellCount + startCellIndex;

    m_bestCostForState[startKey] = startState.pathCost;

    int startHeuristic = heuristicHelper(startState.position, startState.time);

    if(startHeuristic != std::numeric_limits<int>::max()){
        m_openStates.push(OpenEntry{
            startIndex,
            startState.time + startHeuristic,
            startState.pathCost,
            startState.time
        });
    }

    m_bestGoalStateIndex = -1;

    const auto searchStart = Clock::now();
    std::size_t expandedNodes = 0;
    while(!m_openStates.empty() && ((Clock::now() - totalStart) < planningDuration)){
        exploreOpenStates();
        ++expandedNodes;
    }
    const auto searchEnd = Clock::now();

    const auto backtrackStart = Clock::now();
    Coord nextPosition;
    if(m_bestGoalStateIndex != -1){
        nextPosition = returnBestNextStep();
    } else {
        nextPosition = fallbackPosition;
    }
    const auto backtrackEnd = Clock::now();
    robotposeX = nextPosition.x;
    robotposeY = nextPosition.y;
    action_ptr[0] = robotposeX;
    action_ptr[1] = robotposeY;
    PLANNER_LOG("selected action=(" << action_ptr[0] << "," << action_ptr[1] << ")");

    const auto totalEnd = Clock::now();
    const auto resetUs = std::chrono::duration_cast<std::chrono::microseconds>(resetEnd - resetStart).count();
    const auto searchUs = std::chrono::duration_cast<std::chrono::microseconds>(searchEnd - searchStart).count();
    const auto backtrackUs = std::chrono::duration_cast<std::chrono::microseconds>(backtrackEnd - backtrackStart).count();
    const auto totalUs = std::chrono::duration_cast<std::chrono::microseconds>(totalEnd - totalStart).count();
    PLANNER_PROFILE("time=" << curr_time
                    << " reset_us=" << resetUs
                    << " search_us=" << searchUs
                    << " backtrack_us=" << backtrackUs
                    << " total_us=" << totalUs
                    << " expanded=" << expandedNodes);
    
    return;
}
