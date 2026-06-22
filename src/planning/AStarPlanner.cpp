#include "planning/AStarPlanner.h"
#include <cmath>
#include <queue>
#include <unordered_map>
#include <algorithm>

// Internal node used during search
struct Node
{
    int col, row;
    float f, g, h;

    // For the priority queue — lowest f score has highest priority
    bool operator>(const Node& other) const { return f > other.f; }
};

// Helper to encode a (col, row) pair as a single integer key
static int encodeCell(int col, int row, int totalCols)
{
    return row * totalCols + col;
}

float AStarPlanner::heuristic(int col1, int row1, int col2, int row2) const
{
    // Euclidean distance — works well for 8-directional movement
    float dc = static_cast<float>(col2 - col1);
    float dr = static_cast<float>(row2 - row1);
    return std::sqrt(dc * dc + dr * dr);
}

std::vector<Waypoint> AStarPlanner::findPath(
    const OccupancyGrid& grid,
    Waypoint start,
    Waypoint goal)
{
    // Early exit if start or goal are walls
    if (!grid.isTraversable(start.col, start.row) ||
        !grid.isTraversable(goal.col, goal.row))
        return {};

    const int COLS = grid.getCols();

    // Min-heap priority queue ordered by f score
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> openSet;

    // Maps each cell key to its best g score found so far
    std::unordered_map<int, float> gScore;

    // Maps each cell key to the key of the cell it was reached from
    std::unordered_map<int, int> cameFrom;

    // Closed set — cells we've already fully explored
    std::unordered_map<int, bool> closedSet;

    // Initialise with start node
    int startKey = encodeCell(start.col, start.row, COLS);
    float h0 = heuristic(start.col, start.row, goal.col, goal.row);
    openSet.push({start.col, start.row, h0, 0.f, h0});
    gScore[startKey] = 0.f;

    // 8-directional movement (including diagonals)
    const int dc[] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const int dr[] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const float moveCost[] = {1.414f, 1.f, 1.414f, 1.f, 1.f, 1.414f, 1.f, 1.414f};

    while (!openSet.empty())
    {
        Node current = openSet.top();
        openSet.pop();

        int currentKey = encodeCell(current.col, current.row, COLS);

        // Skip if already processed
        if (closedSet[currentKey]) continue;
        closedSet[currentKey] = true;

        // Goal reached — reconstruct path
        if (current.col == goal.col && current.row == goal.row)
        {
            std::vector<Waypoint> path;
            int key = currentKey;
            int goalKey = encodeCell(goal.col, goal.row, COLS);
            int k = goalKey;

            while (cameFrom.count(k))
            {
                int col = k % COLS;
                int row = k / COLS;
                path.push_back({col, row});
                k = cameFrom[k];
            }
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return path;
        }
    }

        // Explore neighbours
for (int i = 0; i < 8; ++i)
{
    int nc = current.col + dc[i];
    int nr = current.row + dr[i];

    if (!grid.isTraversable(nc, nr)) continue;

    // Block diagonal moves through tight corners
    // If moving diagonally, both cardinal neighbours must be free
    bool isDiagonal = (dc[i] != 0 && dr[i] != 0);
    if (isDiagonal)
    {
        if (!grid.isTraversable(current.col + dc[i], current.row) ||
            !grid.isTraversable(current.col, current.row + dr[i]))
            continue;
    }

    int neighbourKey = encodeCell(nc, nr, COLS);
    if (closedSet[neighbourKey]) continue;

    float tentativeG = gScore[currentKey] + moveCost[i];

    if (gScore.find(neighbourKey) == gScore.end() ||
        tentativeG < gScore[neighbourKey])
    {
        gScore[neighbourKey] = tentativeG;
        float h = heuristic(nc, nr, goal.col, goal.row);
        float f = tentativeG + h;
        openSet.push({nc, nr, f, tentativeG, h});
        cameFrom[neighbourKey] = currentKey;
    }
}