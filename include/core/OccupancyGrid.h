#pragma once
#include <vector>
#include <SFML/System/Vector2.hpp>

// Represents the 2D world as a grid of cells.
// Each cell is either FREE or OCCUPIED.
// This is the single source of truth for world state —
// the planner, sensors, and renderer all read from this.

class OccupancyGrid
{
public:
    enum class Cell { Free, Occupied };

    // Construct a grid of (cols x rows) cells,
    // each cell rendered at cellSize x cellSize pixels
    OccupancyGrid(int cols, int rows, float cellSize);

    // cell is either Free and Occupied
    void toggleCell(int col, int row);

    // Set a cell explicitly
    void setCell(int col, int row, Cell value);

    // Query a cell's state
    Cell getCell(int col, int row) const;

    // Returns true if the cell is within grid bounds
    bool inBounds(int col, int row) const;

    // Returns true if the cell is FREE and within bounds
    bool isTraversable(int col, int row) const;

    //  pixel position to grid coordinates
    sf::Vector2i pixelToCell(float x, float y) const;

    // grid coordinates to the pixel centre 
    sf::Vector2f cellToPixel(int col, int row) const;

    // Getters
    int getCols() const { return m_cols; }
    int getRows() const { return m_rows; }
    float getCellSize() const { return m_cellSize; }

    // Reset all cells to Free
    void clear();

private:
    int m_cols;
    int m_rows;
    float m_cellSize;

    // Grid stored as 1D vector, indexed as [row * cols + col]
    std::vector<Cell> m_cells;

    // convert 2D to 1D 
    int index(int col, int row) const { return row * m_cols + col; }
};