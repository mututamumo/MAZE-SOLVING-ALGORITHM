#include "API.h"
#include <stdint.h>
#include <string>

#define SIZE 16
#define INF 255
#define MAX_QUEUE 256

// Directions
enum Direction {
    NORTH = 0,
    EAST  = 1,
    SOUTH = 2,
    WEST  = 3
};

const int dx[4] = {0, 1, 0, -1};
const int dy[4] = {1, 0, -1, 0};

// =====================
// Cell
// =====================
struct Cell {
    uint8_t walls;
    uint8_t distance;
};

Cell maze[SIZE][SIZE];

// =====================
// Queue
// =====================
struct Node {
    int x, y;
};

struct CircularQueue {
    Node data[MAX_QUEUE];
    int front = 0;
    int rear = 0;
};

bool isEmpty(CircularQueue &q) {
    return q.front == q.rear;
}

void enqueue(CircularQueue &q, int x, int y) {
    q.data[q.rear] = {x, y};
    q.rear = (q.rear + 1) % MAX_QUEUE;
}

Node dequeue(CircularQueue &q) {
    Node n = q.data[q.front];
    q.front = (q.front + 1) % MAX_QUEUE;
    return n;
}

// =====================
// Utility
// =====================
int opposite(int d) {
    return (d + 2) % 4;
}

bool hasWall(int x, int y, int d) {
    return maze[x][y].walls & (1 << d);
}

// =====================
// Add wall
// =====================
void addWall(int x, int y, int d) {
    maze[x][y].walls |= (1 << d);

    int nx = x + dx[d];
    int ny = y + dy[d];

    if (nx >= 0 && nx < SIZE && ny >= 0 && ny < SIZE) {
        maze[nx][ny].walls |= (1 << opposite(d));
    }
}

// =====================
// Init
// =====================
void initializeMaze() {
    for (int x = 0; x < SIZE; x++) {
        for (int y = 0; y < SIZE; y++) {
            maze[x][y].walls = 0;
            maze[x][y].distance = INF;
        }
    }
}

void setBoundaryWalls() {
    for (int i = 0; i < SIZE; i++) {
        addWall(i, 0, SOUTH);
        addWall(i, SIZE - 1, NORTH);
        addWall(0, i, WEST);
        addWall(SIZE - 1, i, EAST);
    }
}

// =====================
// FloodFill (BFS)
// =====================
void floodFill(int goalX, int goalY) {

    CircularQueue q;

    for (int x = 0; x < SIZE; x++) {
        for (int y = 0; y < SIZE; y++) {
            maze[x][y].distance = INF;
        }
    }

    maze[goalX][goalY].distance = 0;
    enqueue(q, goalX, goalY);

    while (!isEmpty(q)) {

        Node cur = dequeue(q);

        for (int d = 0; d < 4; d++) {

            if (hasWall(cur.x, cur.y, d)) continue;

            int nx = cur.x + dx[d];
            int ny = cur.y + dy[d];

            if (nx < 0 || nx >= SIZE || ny < 0 || ny >= SIZE) continue;

            if (maze[nx][ny].distance == INF) {
                maze[nx][ny].distance = maze[cur.x][cur.y].distance + 1;
                enqueue(q, nx, ny);
            }
        }
    }
}

// =====================
// Next Cell (FIXED)
// =====================
Node getNextCell(int x, int y) {

    int bestDir = -1;
    int minDist = INF;

    for (int d = 0; d < 4; d++) {

        if (hasWall(x, y, d)) continue;

        int nx = x + dx[d];
        int ny = y + dy[d];

        if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) continue;

        if (maze[nx][ny].distance < minDist) {
            minDist = maze[nx][ny].distance;
            bestDir = d;
        }
    }

    // Safety check
    if (bestDir == -1) {
        API::setColor(x, y, 'R'); // no path found
        return {x, y};
    }

    return {x + dx[bestDir], y + dy[bestDir]};
}

// =====================
// Sensors
// =====================
bool frontSensor() { return API::wallFront(); }
bool leftSensor()  { return API::wallLeft(); }
bool rightSensor() { return API::wallRight(); }

// =====================
// Direction tracking
// =====================
int currentDir = NORTH;

void turnTo(int targetDir) {

    int diff = (targetDir - currentDir + 4) % 4;

    if (diff == 1) {
        API::turnRight();
    } else if (diff == 2) {
        API::turnRight();
        API::turnRight();
    } else if (diff == 3) {
        API::turnLeft();
    }

    currentDir = targetDir;
}

// =====================
// Update walls
// =====================
void updateWalls(int x, int y) {

    if (frontSensor()) addWall(x, y, currentDir);

    int leftDir = (currentDir + 3) % 4;
    if (leftSensor()) addWall(x, y, leftDir);

    int rightDir = (currentDir + 1) % 4;
    if (rightSensor()) addWall(x, y, rightDir);
}

// =====================
// Movement (SAFE)
// =====================
void moveToNext(int &x, int &y, Node next) {

    int targetDir = -1;

    for (int d = 0; d < 4; d++) {
        if (x + dx[d] == next.x && y + dy[d] == next.y) {
            targetDir = d;
            break;
        }
    }

    if (targetDir == -1) return;

    //  Safety: don't move into wall
    if (hasWall(x, y, targetDir)) {
        API::setColor(x, y, 'R');
        return;
    }

    turnTo(targetDir);

    API::moveForward();

    x = next.x;
    y = next.y;
}

// =====================
// MAIN
// =====================
int main() {

    initializeMaze();
    setBoundaryWalls();

    int x = 0, y = 0;

    int goalX = 7;
    int goalY = 7;

    while (!(x == goalX && y == goalY)) {

        API::setColor(x, y,  'G'); // show position
        API::moveForward();

        updateWalls(x, y);

        floodFill(goalX, goalY);

        // Debug distances
        for (int i = 0; i < SIZE; i++) {
            for (int j = 0; j < SIZE; j++) {
                API::setText(i, j, std::to_string(maze[i][j].distance));
            }
        }

        Node next = getNextCell(x, y);

        moveToNext(x, y, next);
    }

    API::setColor(goalX, goalY, 'G');

    return 0;
}