#ifndef PLANNER_HPP
#define PLANNER_HPP

#include <vector>
#include <queue>
#include <limits>
#include <cstdint>
#include <string>
#include <unordered_map>
class Planner{
public:
    Planner(int* map, int collision_thresh, int x_size, int y_size, int* target_traj, int target_steps);
    void ComputeAction(int robotposeX,
                        int robotposeY,
                        int targetposeX,
                        int targetposeY,
                        int curr_time,
                        int* action_ptr,
                        int lookAhead = 0);
    void setExplorationCaptureEnabled(bool enabled);
    void writeExplorationCapture(const std::string& outputPath) const;
private:
    struct Coord{
        int x{};
        int y{};
        bool operator==(const Coord& other) const = default;
    };
    
    struct Node{
        float g{std::numeric_limits<float>::max()};
        float h{};
        float cost() const{
            return g + h;
        }
        Coord position;
        bool visited{false};
        Coord parent;
        bool isInitialized{false};
        bool operator==(const Node& node) const {
            return position == node.position;
        }
    };

    struct State {
        Coord position;
        int time{};
        int pathCost{};
        int parentIndex{-1};
    };
    std::vector<State> m_allStates;
    int m_bestGoalStateIndex{};

    struct ExplorationRecord {
        int stateIndex{};
        int x{};
        int y{};
        int time{};
        int pathCost{};
        int estimatedCatchTime{};
        int parentIndex{-1};
    };

    bool m_explorationCaptureEnabled{false};
    bool m_captureCurrentSearch{false};
    std::vector<ExplorationRecord> m_explorationRecords;

    struct OpenEntry {
        int stateIndex{};
        int estimatedCatchTime{};
        int pathCost{};
        int stateTime{};
    };

    std::uint64_t m_mapCellCount;

    struct LowerPriorityState {
        bool operator()(const OpenEntry& a, const OpenEntry& b) const {
            if (a.estimatedCatchTime != b.estimatedCatchTime)
                return a.estimatedCatchTime > b.estimatedCatchTime;

            if (a.stateTime != b.stateTime)
                return a.stateTime < b.stateTime;  // Prefer larger time

            return a.pathCost > b.pathCost;
        }
    };

    std::priority_queue<OpenEntry, std::vector<OpenEntry>, LowerPriorityState> m_openStates;
    std::unordered_map<std::uint64_t, int> m_bestCostForState;
    
    int* m_map;
    int m_collisionThreshold;
    int m_mapXSize;
    int m_mapYSize;
    int* m_targetTraj;
    int m_targetSteps;
    std::vector<int> deltaX;
    std::vector<int> deltaY;

    struct LowerPriority {
        bool operator()(const Node& a, const Node& b) const {
            if (a.cost() == b.cost()) {
                return a.h > b.h;
            }
            return a.cost() > b.cost();
        }
    };

    std::priority_queue<Node, std::vector<Node>, LowerPriority> m_openNodes{};

    std::vector<Node> m_nodesVector{};

    void exploreOpenStates();

    //helpers
    float distanceTo(const Node& a, const Node&b);
    float distanceTo(const Coord& a, const Coord&b);
    Node& createNode(const Coord& position, const Node& goal);
    Node& createNode(const Coord& position, const Coord& goal);
    bool mapBoundsCheck(const Coord& position);
    bool nodeCostCheck(const Coord& position);
    Node& getNodeFromCoord(const Coord& position);
    Coord returnBestNextStep();
    Coord computeGoalCoordinate(int curr_time, int lookAhead);
    void resetSearch();
    int getLeastTimeToTarget(const Coord& start, const Coord& goal);
    int heuristicHelper(const Coord& candidate, const int candidateTime);
    Coord computeFallbackAction(const Coord& currentNode, const int currentTime);
    std::uint64_t getMapIndexFromState(State state);

};
#endif // PLANNER_HPP
