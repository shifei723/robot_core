#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <unordered_map>

using namespace std;
using namespace Eigen;

AStar::~AStar()
{
    for (int i = 0; i < POOL_SIZE_(0); i++)
        for (int j = 0; j < POOL_SIZE_(1); j++)
            for (int k = 0; k < POOL_SIZE_(2); k++)
                delete GridNodeMap_[i][j][k];
}

void AStar::initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;

    GridNodeMap_ = new GridNodePtr **[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new GridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++)
            {
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

    grid_map_ = occ_map;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("Start point is insdide an obstacle.");
        do
        {
            start_pt -= start_to_end * step_size_;
            if (!Coord2Index(start_pt, start_idx))
                return false;

            occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"), "[Astar] Start point outside the map region.");
                return false;
            }
        } while (occ);
    }

    occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("End point is insdide an obstacle.");
        do
        {
            end_pt += start_to_end * step_size_;
            if (!Coord2Index(end_pt, end_idx))
                return false;

            occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"), "[Astar] End point outside the map region.");
                return false;
            }
        } while (occ);
    }

    return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt, double timeout_s)
{
    const auto time_1 = std::chrono::steady_clock::now();
    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;
    if (std::isfinite(height_lattice_anchor)) center_.z()=height_lattice_anchor;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
                     "Unable to handle the initial or end point, force return!");
        return ASTAR_RET::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const double search_yaw = std::atan2(search_end(1) - search_start(1),
                                         search_end(0) - search_start(0));

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

    std::priority_queue<OpenEntry, std::vector<OpenEntry>, NodeComparator> empty;
    openSet_.swap(empty);

    GridNodePtr neighborPtr = NULL;
    GridNodePtr current = NULL;

    endPtr->index = end_idx;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    openSet_.push({startPtr,startPtr->gScore,startPtr->fScore}); //put start in open set

    double tentative_gScore;
    std::unordered_map<std::uint64_t, int> occupancy_cache;
    occupancy_cache.reserve(4096);
    std::unordered_map<std::uint64_t,double> preference_cache;

    int num_iter = 0;
    while (!openSet_.empty())
    {
        num_iter++;
        const auto entry = openSet_.top();
        current = entry.node;
        if (entry.g != current->gScore || current->state == GridNode::CLOSEDSET) { openSet_.pop(); continue; }
        openSet_.pop();

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            // ros::Time time_2 = ros::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            gridPath_ = retrievePath(current);
            return ASTAR_RET::SUCCESS;
        }
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

        // 显式搜索 xyz 邻域。低横梁场景需要在进入横梁前下降、离开后恢复，
        // 不能把 z 固定在起终点的线性插值平面上。
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                for (int dz = -1; dz <= 1; dz++)
                {
                    if (dx == 0 && dy == 0 && dz == 0)
                        continue;

                    Vector3i neighborIdx;
                    neighborIdx(0) = (current->index)(0) + dx;
                    neighborIdx(1) = (current->index)(1) + dy;
                    neighborIdx(2) = (current->index)(2) + dz;

                    if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                    {
                        continue;
                    }

                    neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                    neighborPtr->index = neighborIdx;

                    bool flag_explored = neighborPtr->rounds == rounds_;

                    if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                    {
                        continue; //in closed set.
                    }


                    const bool vertical_step = dx == 0 && dy == 0;
                    const double neighbor_yaw = vertical_step
                                                    ? search_yaw
                                                    : std::atan2(static_cast<double>(dy), static_cast<double>(dx));
                    const int yaw_bin = vertical_step ? 9 : (dx + 1) * 3 + (dy + 1);
                    const std::uint64_t voxel_key =
                        (static_cast<std::uint64_t>(neighborIdx(0)) * POOL_SIZE_(1) + neighborIdx(1)) *
                            POOL_SIZE_(2) +
                        neighborIdx(2);
                    const std::uint64_t occupancy_key = voxel_key * 10 + yaw_bin;
                    const auto cached = occupancy_cache.find(occupancy_key);
                    const int occupancy = cached == occupancy_cache.end()
                                              ? occupancy_cache.emplace(
                                                    occupancy_key,
                                                    checkOccupancy(Index2Coord(neighborPtr->index), neighbor_yaw))
                                                    .first->second
                                              : cached->second;
                    if (occupancy)
                    {
                        continue;
                    }

                    // A free destination does not certify a traversable edge.
                    // For diagonal moves reject occupied face/edge neighbours,
                    // then check the continuous midpoint. Otherwise A* can
                    // repeatedly return a corner-cutting seed that every final
                    // spline certificate correctly rejects.
                    bool edge_blocked=false;
                    const int axes=(dx!=0?1:0)|(dy!=0?2:0)|(dz!=0?4:0);
                    for(int mask=1;mask<8 && !edge_blocked;++mask) {
                        if(mask==axes || (mask&axes)!=mask)continue;
                        Vector3i side=current->index;
                        if(mask&1)side.x()+=dx;
                        if(mask&2)side.y()+=dy;
                        if(mask&4)side.z()+=dz;
                        const std::uint64_t key=((static_cast<std::uint64_t>(side.x())*POOL_SIZE_(1)+side.y())*POOL_SIZE_(2)+side.z())*10+yaw_bin;
                        auto found=occupancy_cache.find(key);
                        const int value=found!=occupancy_cache.end()?found->second:
                            occupancy_cache.emplace(key,checkOccupancy(Index2Coord(side),neighbor_yaw)).first->second;
                        edge_blocked=value!=0;
                    }
                    if(!edge_blocked) {
                        const Vector3d middle=(Index2Coord(current->index)+Index2Coord(neighborIdx))*.5;
                        edge_blocked=checkOccupancy(middle,neighbor_yaw)!=0;
                    }
                    if(edge_blocked)continue;

                    const double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                    double preference=0;
                    if(soft_cost) {
                      const auto found=preference_cache.find(voxel_key);
                      preference=found!=preference_cache.end() ? found->second :
                        preference_cache.emplace(voxel_key,std::max(0.0,soft_cost(Index2Coord(neighborPtr->index)))).first->second;
                    }
                    // Infinite cost denotes a mandatory local unknown-region
                    // exclusion, not a very expensive traversable soft cell.
                    if(!std::isfinite(preference)) continue;
                    tentative_gScore = current->gScore + static_cost*(1.0+preference);

                    if (!flag_explored)
                    {
                        // Only mark visited after accepting the collision-free state.
                        neighborPtr->rounds = rounds_;
                        neighborPtr->state = GridNode::OPENSET;
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        openSet_.push({neighborPtr,neighborPtr->gScore,neighborPtr->fScore}); //put neighbor in open set and record it.
                    }
                    else if (tentative_gScore < neighborPtr->gScore)
                    { //in open set and need update
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        openSet_.push({neighborPtr,neighborPtr->gScore,neighborPtr->fScore});
                    }
                }
        const auto time_2 = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(time_2 - time_1).count() > timeout_s)
        {
            RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                        "A-star timeout after %.2fs: iter=%d, start=[%.2f %.2f %.2f], end=[%.2f %.2f %.2f]",
                        timeout_s, num_iter, search_start(0), search_start(1), search_start(2),
                        search_end(0), search_end(1), search_end(2));
            return ASTAR_RET::SEARCH_ERR;
        }
    }

    const auto time_2 = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
    if (elapsed > 0.1)
        RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "A-star path search took %.3fs, iter=%d", elapsed, num_iter);

    return ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    return path;
}
