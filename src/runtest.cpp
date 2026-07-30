/*=================================================================
 *
 * runtest.cpp
 *
 *=================================================================*/
#include <math.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>

#include "../include/Planner.hpp"

#ifndef MAPS_DIR
#define MAPS_DIR "maps"
#endif
#ifndef OUTPUT_DIR
#define OUTPUT_DIR "output"
#endif

namespace fs = std::filesystem;

int runMap(const std::string& mapName, bool captureExploration)
{
    // READ PROBLEM
    std::string mapDirPath = MAPS_DIR;
    std::string mapFilePath = mapDirPath + "/" + mapName;
    std::cout << "Reading problem definition from: " << mapFilePath << std::endl;

    std::ifstream myfile;
    myfile.open(mapFilePath);
    if (!myfile.is_open()) {
        std::cout << "Failed to open the file:" << mapFilePath << std::endl;
        return -1;
    }

    // read map size
    char letter;
    std::string line;
    int x_size, y_size;

    myfile >> letter;
    if (letter != 'N')
    {
        std::cout << "error parsing file" << std::endl;
        return -1;
    }
    
    myfile >> x_size >> letter >> y_size;
    std:: cout << "map size: " << x_size << letter << y_size << std::endl;

    // read collision threshold
    int collision_thresh;
    myfile >> letter;
    if (letter != 'C')
    {
        std::cout << "error parsing file" << std::endl;
        return -1;
    }
    
    myfile >> collision_thresh;
    std:: cout << "collision threshold: " << collision_thresh << std::endl;

    // read robot position
    int robotposeX, robotposeY;
    myfile >> letter;
    if (letter != 'R')
    {
        std::cout << "error parsing file" << std::endl;
        return -1;
    }
    
    myfile >> robotposeX >> letter >> robotposeY;
    std:: cout << "robot pose: " << robotposeX << letter << robotposeY << std::endl;

    // read trajectory
    std::vector<std::vector<int>> traj;

    do {
        std::getline(myfile, line);
    } while (line != "T");

    while (std::getline(myfile, line) && line != "M")
    {
        std::stringstream ss(line);
        int num1, num2;
        ss >> num1 >> letter >> num2;
        traj.push_back({num1, num2});
    }

    int target_steps = traj.size();
    std::vector<int> target_traj(2*target_steps);
    for (size_t i = 0; i < target_steps; ++i)
    {
        target_traj[i] = traj[i][0];
        target_traj[i + target_steps] = traj[i][1];
    }

    std::cout << "target_steps: " << target_steps << std::endl;

    // read map
    std::vector<int> map(x_size*y_size);
    for (size_t i=0; i<x_size; i++)
    {
        std::getline(myfile, line);
        std::stringstream ss(line);
        for (size_t j=0; j<y_size; j++)
        {
            double value;
            ss >> value;

            map[j*x_size+i] = (int) value;
            if (j != y_size-1) ss.ignore();
        }
    }

    myfile.close();
    std::cout << "\nRunning planner" << std::endl;

    // CONTROL LOOP
    int curr_time = 0;
    int action_ptr[2];
    int targetposeX, targetposeY;
    int newrobotposeX, newrobotposeY;

    int numofmoves = 0;
    bool caught = false;
    int pathcost = 0;
    int lookAhead = 1;

    std::string outputDir = OUTPUT_DIR;
    fs::create_directories(outputDir);
    std::string mapStem = fs::path(mapName).stem().string();
    std::string outputFilePath = outputDir + "/robot_trajectory_" + mapStem + ".txt";
    std::ofstream output_file(outputFilePath);
    std::cout << "Writing robot trajectory to: " << outputFilePath << std::endl;
    if (!output_file.is_open()) {
        std::cerr << "Failed to open the file: " << outputFilePath << std::endl;
        return 1;
    }

    output_file << curr_time << "," << robotposeX << "," << robotposeY << std::endl;
    Planner PlannerInstance = Planner(map.data(), collision_thresh, x_size, y_size, target_traj.data(), target_steps);
    PlannerInstance.setExplorationCaptureEnabled(captureExploration);

    while (true)
    {
        auto start = std::chrono::high_resolution_clock::now();

        targetposeX = target_traj[curr_time];
        targetposeY = target_traj[curr_time + target_steps];
        
        PlannerInstance.ComputeAction(robotposeX,
                                       robotposeY,
                                       targetposeX,
                                       targetposeY,
                                       curr_time,
                                       action_ptr,
                                       lookAhead);
        newrobotposeX = action_ptr[0];
        newrobotposeY = action_ptr[1];

        if (newrobotposeX < 1 || newrobotposeX > x_size || newrobotposeY < 1 || newrobotposeY > y_size)
        {
            std::cout << "ERROR: out-of-map robot position commanded\n" << std::endl;
            return -1;
        }

        if (map[(newrobotposeY-1)*x_size + newrobotposeX-1] >= collision_thresh)
        {
            std::cout << "ERROR: planned action leads to collision\n" << std::endl;
            return -1;
        }

        if (abs(robotposeX-newrobotposeX)>1 || abs(robotposeY-newrobotposeY)>1)
        {
            std::cout << "ERROR: invalid action commanded. robot must move on 8-connected grid.\n" << std::endl;
            return -1;
        }
        
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::seconds>(end - start).count();
        std::cout << "move duration was: " << duration << std::endl;

        if (captureExploration && curr_time == 0)
        {
            std::string explorationFilePath = outputDir + "/explored_states_" + mapStem + "_t0.csv";
            PlannerInstance.writeExplorationCapture(explorationFilePath);
            std::cout << "Exploration capture complete. Stopping after the first planner step." << std::endl;
            output_file.close();
            return 0;
        }

        int movetime = std::max(1, (int)std::ceil(duration));

        if (newrobotposeX == robotposeX && newrobotposeY == robotposeY)
            numofmoves -= 1;
        
        if (curr_time + movetime >= target_steps)
            break;
        
        curr_time = curr_time + movetime;
        numofmoves = numofmoves + 1;
        pathcost = pathcost + movetime*map[(robotposeY-1)*x_size + robotposeX-1];

        robotposeX = newrobotposeX;
        robotposeY = newrobotposeY;

        output_file << curr_time << "," << robotposeX << "," << robotposeY << std::endl;

        // check if target is caught
        float thresh = 0.5;
        targetposeX = target_traj[curr_time];
        targetposeY = target_traj[curr_time + target_steps];
        if (abs(robotposeX - targetposeX) <= thresh && abs(robotposeY-targetposeY) <= thresh)
        {
            caught = true;
            break;
        }
    }

    output_file.close();

    std::cout << "\nRESULT" << std::endl;
    std::cout << "target caught = " << caught << std::endl;
    std::cout << "time taken (s) = " << curr_time << std::endl;
    std::cout << "moves made = " << numofmoves << std::endl;
    std::cout << "path cost = " << pathcost << std::endl;

    return 0;
}

int main(int argc, char *argv[])
{
    std::vector<std::string> mapNames;
    bool captureExploration = false;

    for (int index = 1; index < argc; ++index)
    {
        std::string argument = argv[index];
        if (argument == "--capture-exploration")
        {
            captureExploration = true;
        }
        else
        {
            mapNames.push_back(argument);
        }
    }

    if (mapNames.empty())
    {
        for (const auto& entry : fs::directory_iterator(MAPS_DIR))
        {
            if (entry.is_regular_file() && entry.path().extension() == ".txt")
            {
                mapNames.push_back(entry.path().filename().string());
            }
        }
        std::sort(mapNames.begin(), mapNames.end());
    }
    else if (mapNames.size() > 1)
    {
        std::cout << "Usage: run_test [map file] [--capture-exploration]" << std::endl;
        std::cout << "No argument runs all maps in " << MAPS_DIR << std::endl;
        return -1;
    }

    int result = 0;
    for (const std::string& mapName : mapNames)
    {
        std::cout << "\n================ " << mapName << " ================" << std::endl;
        int mapResult = runMap(mapName, captureExploration);
        if (mapResult != 0)
        {
            result = mapResult;
        }
    }

    return result;
}
