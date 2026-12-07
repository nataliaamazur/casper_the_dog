#include <Arduino.h>
#include <math.h>
#include "path_planner.h"
#include "config.h"

// Sample points in the order they will be visited (meters, field frame, start = (0,0))
static Point2D points[MAX_SAMPLE_POINTS];
static int     total_points    = 0;    // how many points are stored
static int     next_index = 0;    // index of the next point to hand out

void planner_reset(void) {
    total_points    = 0;
    next_index = 0;
}

// Field split into cells: columns along x (width), rows along y (height)
static int   columns   = 0, rows   = 0;
static float cell_w = 0, cell_h = 0;    // size of one cell in meters

// Splits the field into cells of at most SAMPLE_CELL_SIZE_M, and finer if fewer than min_cells fit.
// Returns false if the size is invalid.
static bool compute_cells(float width_m, float height_m, int min_cells) {
    if (width_m  <= 0 || width_m  > MAX_FIELD_SIZE_M) return false;
    if (height_m <= 0 || height_m > MAX_FIELD_SIZE_M) return false;

    columns = (int)ceil(width_m  / SAMPLE_CELL_SIZE_M);     // ceil rounds the number up
    rows = (int)ceil(height_m / SAMPLE_CELL_SIZE_M);

    // Not enough cells: split the bigger cell side until min_cells fit
    while (columns * rows < min_cells) {
        if (width_m / columns >= height_m / rows) columns++;
        else                                      rows++;
    }

    cell_w = width_m  / columns;
    cell_h = height_m / rows;
    return true;
}

// Centre of the k-th cell along the snake path: row 0 left -> right, row 1 right -> left, ...
static Point2D snake_cell_centre(int k) {
    int r = k / columns;                     // which row
    int c = k % columns;                     // position within that row
    if (r % 2 == 1) c = columns - 1 - c;     // odd rows run backwards
    return { (c + 0.5f) * cell_w, (r + 0.5f) * cell_h };
}

int planner_suggest_points(float width_m, float height_m) {
    if (!compute_cells(width_m, height_m, MIN_SAMPLE_POINTS)) return 0;
    int n = columns * rows;
    if (n > MAX_SAMPLE_POINTS) n = MAX_SAMPLE_POINTS;
    return n;
}

// Plans sample points over the area, in snake order. The cells are always computed
// again here, so it works whether the user kept the suggestion, lowered it or raised it.
// Returns false (and leaves no points) if the size or the number of points is invalid.
bool planner_generate_grid(float width_m, float height_m, int number_of_points) {
    planner_reset();                                          // a failed call leaves an empty plan
    if (number_of_points < MIN_SAMPLE_POINTS || number_of_points > MAX_SAMPLE_POINTS) return false;
    if (!compute_cells(width_m, height_m, number_of_points)) return false;   // splits finer if needed

    int cells = columns * rows;                               // always >= number_of_points here

    // Spread the points evenly along the snake: point i takes the middle cell of its share
    // Same number of points as cells -> every cell is used.
    // Example: 12 cells, 6 points -> cells 1, 3, 5, 7, 9, 11
    for (int i = 0; i < number_of_points; i++) {
        int k = (2 * i + 1) * cells / (2 * number_of_points);
        points[i] = snake_cell_centre(k);
    }
    total_points = number_of_points;
    return true;
}

bool planner_has_next_points(void) {
    return next_index < total_points;
}

Point2D planner_next_waypoint(void) {
    if (!planner_has_next_points()) return planner_home_position();  
    return points[next_index++];            // returns the next point and moves on to the one after it
}

int planner_points_total(void)     { return total_points; }
int planner_points_completed(void) { return next_index; }

Point2D planner_home_position(void) {
    return { 0.0f, 0.0f };                                // the robot starts in the corner (0, 0)
}