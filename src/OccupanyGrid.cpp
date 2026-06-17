#include "core/OccupancyGrid.h"
#include <algorithm>

//initializing
OccupancyGrid::OccupancyGrid(int cols, int rows, float cellSize)
    : m_cols(cols)
    , m_rows(rows)
    , m_cellSize(cellSize)
    , m_cells(cols * rows, Cell::Free)  // initialise every cell to Free
{
}

void OccupancyGrid::toggleCell(int col, int row)
{
    if (!inBounds(col, row)) return;

    Cell& cell = m_cells[index(col, row)];
    //toggles between free and occupied
    cell = (cell == Cell::Free) ? Cell::Occupied : Cell::Free;
}

void OccupancyGrid::setCell(int col, int row, Cell value)
{
    if (!inBounds(col, row)) return;
    m_cells[index(col, row)] = value;
}

OccupancyGrid::Cell OccupancyGrid::getCell(int col, int row) const
{
    if (!inBounds(col, row)) return Cell::Occupied; // treat out of bounds as walls
    return m_cells[index(col, row)];
}

bool OccupancyGrid::inBounds(int col, int row) const
{
    return col >= 0 && col < m_cols && row >= 0 && row < m_rows;
}

bool OccupancyGrid::isTraversable(int col, int row) const
{
    return inBounds(col, row) && getCell(col, row) == Cell::Free;
}

sf::Vector2i OccupancyGrid::pixelToCell(float x, float y) const
{
    int col = static_cast<int>(x / m_cellSize);
    int row = static_cast<int>(y / m_cellSize);
    return sf::Vector2i(col, row);
}

sf::Vector2f OccupancyGrid::cellToPixel(int col, int row) const
{
    // Returns the pixel coordinate of the centre of the cell to draw robot
    float x = col * m_cellSize + m_cellSize / 2.f;
    float y = row * m_cellSize + m_cellSize / 2.f;
    return sf::Vector2f(x, y);
}

void OccupancyGrid::clear()
{
    std::fill(m_cells.begin(), m_cells.end(), Cell::Free);
}