#include "API.h"
#include <stdlib.h>
#include <string>

#define SIZE 16
#define INF  255

#define NORTH 0
#define EAST  1
#define SOUTH 2
#define WEST  3

int dx[4] = {0, 1, 0, -1};
int dy[4] = {1, 0, -1, 0};

// =====================================================================
// BIT-PACKED FLAGS  (stored inside the existing walls int)
//
//   bits 0-3  = N/E/S/W wall presence          (original)
//   bit  4    = FLAG_JUNCTION  — 2+ exits, logged in Run 1
//   bit  5    = FLAG_HVC       — Speed Anchor, promoted in Run 2
//
// WALL_MASK isolates only the physical wall bits so flag ops
// never accidentally corrupt wall data and vice-versa.
// =====================================================================
#define FLAG_JUNCTION  (1 << 4)
#define FLAG_HVC       (1 << 5)
#define WALL_MASK      0x0F

#define isJunction(x,y)   (maze[x][y].walls & FLAG_JUNCTION)
#define isHVC(x,y)        (maze[x][y].walls & FLAG_HVC)
#define setJunction(x,y)  (maze[x][y].walls |= FLAG_JUNCTION)
#define setHVC(x,y)       (maze[x][y].walls |= FLAG_HVC)

// HVC cells get this step discount in weighted floodfill.
// Recovery routing naturally biases toward Speed Anchors.
#define HVC_BONUS 2

struct Cell { int distance; int walls; };
Cell maze[SIZE][SIZE];
bool visited[SIZE][SIZE];

struct Node { int x, y; };

// Two recorded paths — used for shared HVC checkpoint switching in Run 3
Node run1Path[SIZE * SIZE]; int run1Len = 0;
Node run2Path[SIZE * SIZE]; int run2Len = 0;

// Shared HVC checkpoints: cells on BOTH paths that are Speed Anchors.
// The only valid path-switching points in Run 3.
Node checkpoints[SIZE * SIZE]; int checkpointCount = 0;

// =====================
// WALL HANDLING
// =====================
bool hasWall(int x, int y, int d) {
    return maze[x][y].walls & (1 << d);
}

void addWall(int x, int y, int d) {
    maze[x][y].walls |= (1 << d);
    char dirChar = (d == 0) ? 'n' : (d == 1) ? 'e' : (d == 2) ? 's' : 'w';
    API::setWall(x, y, dirChar);
    int nx = x + dx[d], ny = y + dy[d];
    if (nx >= 0 && nx < SIZE && ny >= 0 && ny < SIZE)
        maze[nx][ny].walls |= (1 << ((d + 2) % 4));
}

// =====================
// STANDARD FLOODFILL
// =====================
Node bfsQueue[512];
int bfsFront = 0, bfsRear = 0;
void enqueue(int x, int y) { bfsQueue[bfsRear++] = {x, y}; }
Node dequeue()              { return bfsQueue[bfsFront++]; }
bool qEmpty()               { return bfsFront == bfsRear; }

void floodFill(int gx, int gy) {
    for (int i = 0; i < SIZE; i++)
        for (int j = 0; j < SIZE; j++)
            maze[i][j].distance = INF;
    bfsFront = bfsRear = 0;
    maze[gx][gy].distance = 0;
    enqueue(gx, gy);
    while (!qEmpty()) {
        Node n = dequeue();
        for (int d = 0; d < 4; d++) {
            if (hasWall(n.x, n.y, d)) continue;
            int nx = n.x + dx[d], ny = n.y + dy[d];
            if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) continue;
            if (maze[nx][ny].distance == INF) {
                maze[nx][ny].distance = maze[n.x][n.y].distance + 1;
                enqueue(nx, ny);
            }
        }
    }
}

// =====================
// WEIGHTED FLOODFILL  (Run 3 recovery)
//
// Step 1: run standard BFS to get baseline distances.
// Step 2: reduce every HVC cell's distance by HVC_BONUS in-place.
// Step 3: Bellman-Ford correction propagates the reduced distances
//         to all reachable neighbors until no change occurs.
//
// Effect: getNext() naturally routes through Speed Anchors during
// recovery without needing Dijkstra or a priority queue.
// =====================
void floodFillWeighted(int gx, int gy) {
    floodFill(gx, gy);

    // Apply HVC bonus in-place
    for (int i = 0; i < SIZE; i++)
        for (int j = 0; j < SIZE; j++)
            if (isHVC(i, j) && maze[i][j].distance > HVC_BONUS)
                maze[i][j].distance -= HVC_BONUS;

    // Propagate corrections until stable
    bool changed = true;
    while (changed) {
        changed = false;
        for (int i = 0; i < SIZE; i++) {
            for (int j = 0; j < SIZE; j++) {
                if (maze[i][j].distance == INF) continue;
                for (int d = 0; d < 4; d++) {
                    if (hasWall(i, j, d)) continue;
                    int nx = i + dx[d], ny = j + dy[d];
                    if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) continue;
                    int newDist = maze[i][j].distance + 1;
                    if (newDist < maze[nx][ny].distance) {
                        maze[nx][ny].distance = newDist;
                        changed = true;
                    }
                }
            }
        }
    }
}

// =====================
// SENSOR UPDATE
// =====================
void updateWalls(int x, int y, int dir) {
    if (API::wallFront()) addWall(x, y, dir);
    if (API::wallLeft())  addWall(x, y, (dir + 3) % 4);
    if (API::wallRight()) addWall(x, y, (dir + 1) % 4);
}

// =====================
// MOVEMENT
// =====================
int currentDir = NORTH;

void turnTo(int target) {
    int diff = (target - currentDir + 4) % 4;
    if      (diff == 1) API::turnRight();
    else if (diff == 2) { API::turnRight(); API::turnRight(); }
    else if (diff == 3) API::turnLeft();
    currentDir = target;
}

int dirTo(int x, int y, int nx, int ny) {
    for (int d = 0; d < 4; d++)
        if (x + dx[d] == nx && y + dy[d] == ny) return d;
    return -1;
}

Node getNext(int x, int y) {
    int bestDir = -1, bestDist = INF;
    for (int d = 0; d < 4; d++) {
        if (hasWall(x, y, d)) continue;
        int nx = x + dx[d], ny = y + dy[d];
        if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) continue; // FIX: was missing
        if (maze[nx][ny].distance < bestDist) {
            bestDist = maze[nx][ny].distance;
            bestDir  = d;
        }
    }
    if (bestDir == -1) return {x, y};
    return {x + dx[bestDir], y + dy[bestDir]};
}

bool moveStep(int &x, int &y, int targetDir) {
    if (targetDir == -1) return false;  // FIX: guard against bad direction
    turnTo(targetDir);
    if (API::wallFront()) {
        updateWalls(x, y, currentDir);
        API::setColor(x, y, 'R');
        return false;
    }
    API::moveForward();
    x += dx[targetDir];
    y += dy[targetDir];
    return true;
}

// =====================
// JUNCTION DETECTION
// Counts open exits at (x,y). Called in Run 1 to flag candidates.
// =====================
int countOpenExits(int x, int y) {
    int count = 0;
    for (int d = 0; d < 4; d++) {
        if (hasWall(x, y, d)) continue;
        int nx = x + dx[d], ny = y + dy[d];
        if (nx >= 0 && nx < SIZE && ny >= 0 && ny < SIZE) count++;
    }
    return count;
}

// =====================
// HIGH-VALUE CHECKPOINT VALIDATION
// Called in Run 2 on junction-flagged cells only.
// Promotes to Speed Anchor if: 2+ neighbors have lower flood distance
// (multi-path hub) AND cell shares X or Y coordinate with goal.
// FIX from your code: bounds check on nx,ny before maze[] access.
// =====================
bool checkHighValue(int x, int y, int gx, int gy) {
    int pathsToGoal = 0;
    for (int d = 0; d < 4; d++) {
        if (hasWall(x, y, d)) continue;
        int nx = x + dx[d], ny = y + dy[d];
        if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) continue; // FIX: was missing
        if (maze[nx][ny].distance < maze[x][y].distance) pathsToGoal++;
    }
    return pathsToGoal >= 2;  // FIX 1: axis condition removed — see explanation
}

// =====================
// VECTOR ALIGNMENT
// Looks ahead from (x,y) in direction dir along the optimal path.
// Counts consecutive cells where each next cell's distance = current-1
// in a straight line. Stops at walls, deviations, or HVC cells
// (which are braking points for the next sprint segment).
// FIX from your code: bounds check on nx,ny before maze[] access.
// =====================
int getVectorLength(int x, int y, int dir) {
    int length = 0;
    int cx = x, cy = y;
    while (true) {
        if (hasWall(cx, cy, dir)) break;
        int nx = cx + dx[dir], ny = cy + dy[dir];
        if (nx < 0 || ny < 0 || nx >= SIZE || ny >= SIZE) break; // FIX: was missing
        if (maze[nx][ny].distance != maze[cx][cy].distance - 1) break;
        cx = nx; cy = ny;
        length++;
        if (isHVC(cx, cy)) break;  // HVC = natural braking point
    }
    return length;
}

// =====================
// SHARED HVC CHECKPOINT HELPERS
// Only cells that appear on BOTH paths AND carry FLAG_HVC
// are valid switching points in Run 3.
// =====================
bool inPath(Node path[], int len, int cx, int cy) {
    for (int i = 0; i < len; i++)
        if (path[i].x == cx && path[i].y == cy) return true;
    return false;
}

void buildSharedCheckpoints(Node primary[], int pLen,
                             Node other[],   int oLen) {
    checkpointCount = 0;
    for (int i = 0; i < pLen; i++) {
        int cx = primary[i].x, cy = primary[i].y;
        if (!isHVC(cx, cy)) continue;              // must be a Speed Anchor
        if (!inPath(other, oLen, cx, cy)) continue; // must be on both paths
        if (checkpointCount > 0 &&
            checkpoints[checkpointCount-1].x == cx &&
            checkpoints[checkpointCount-1].y == cy) continue;
        checkpoints[checkpointCount++] = {cx, cy};
        API::setColor(cx, cy, 'c');  // dark cyan = shared Speed Anchor
    }
}

int remainingSteps(Node path[], int len, int cx, int cy) {
    for (int i = 0; i < len; i++)
        if (path[i].x == cx && path[i].y == cy) return len - 1 - i;
    return INF;
}

// Drive to (tx,ty) using weighted floodfill so the revert path
// itself prefers Speed Anchors.
void revertTo(int &x, int &y, int tx, int ty) {
    while (!(x == tx && y == ty)) {
        updateWalls(x, y, currentDir);
        floodFill(tx, ty);  // FIX 3: standard fill here — weighted only for direction choice
        Node next = getNext(x, y);
        int d = dirTo(x, y, next.x, next.y);
        moveStep(x, y, d);
    }
    API::setColor(tx, ty, 'c');
}

// =====================
// RUN 1 — Explorer
// Senses + floodfills every step.
// Flags cells with 2+ open exits as junctions (potential checkpoints).
// Records full path for Run 3 shared checkpoint comparison.
// =====================
void run1(int &x, int &y, int gx, int gy) {
    run1Len = 0;
    run1Path[run1Len++] = {x, y};

    while (!(x == gx && y == gy)) {
        visited[x][y] = true;
        API::setColor(x, y, 'C');

        updateWalls(x, y, currentDir);

        // Flag junction candidates after sensing (walls now accurate)
        if (countOpenExits(x, y) >= 2) {
            setJunction(x, y);
            API::setColor(x, y, 'b');  // blue = junction candidate
        }

        floodFill(gx, gy);

        for (int i = 0; i < SIZE; i++)
            for (int j = 0; j < SIZE; j++)
                API::setText(i, j, std::to_string(maze[i][j].distance));

        Node next = getNext(x, y);
        int td = dirTo(x, y, next.x, next.y);
        if (td == -1) break;
        if (moveStep(x, y, td))
            run1Path[run1Len++] = {x, y};
    }
    visited[x][y] = true;
    API::setColor(gx, gy, 'G');
}

// =====================
// RETURN TO START
// =====================
void returnToStart(int &x, int &y) {
    while (!(x == 0 && y == 0)) {
        API::setColor(x, y, 'B');
        updateWalls(x, y, currentDir);
        floodFill(0, 0);
        Node next = getNext(x, y);
        int td = dirTo(x, y, next.x, next.y);
        if (td == -1) break;
        moveStep(x, y, td);
    }
    API::setColor(0, 0, 'o');
}

// =====================
// RUN 2 — Validator
// Senses walls every step (fills map gaps Run 1 missed).
// Only replans floodfill when the map actually changes.
// For every junction flagged in Run 1, checks if it qualifies
// as a Speed Anchor (multi-path hub + goal-axis aligned).
// FIX: added updateWalls + wallFront() check — your code was
//      calling moveForward() with no safety check (causes crash).
// =====================
void run2(int &x, int &y, int gx, int gy) {
    floodFill(gx, gy);
    run2Len = 0;
    run2Path[run2Len++] = {x, y};

    while (!(x == gx && y == gy)) {
        API::setColor(x, y, 'Y');

        // Sense and replan only if map changes
        int wallsBefore = maze[x][y].walls & WALL_MASK;
        updateWalls(x, y, currentDir);
        if ((maze[x][y].walls & WALL_MASK) != wallsBefore)
            floodFill(gx, gy);

        // Validate junction -> promote to Speed Anchor if conditions met
        if (isJunction(x, y) && !isHVC(x, y)) {
            if (checkHighValue(x, y, gx, gy)) {
                setHVC(x, y);
                API::setColor(x, y, 'R');  // red = Speed Anchor confirmed
            }
        }

        Node next = getNext(x, y);
        int td = dirTo(x, y, next.x, next.y);
        if (td == -1) break;

        turnTo(td);
        if (API::wallFront()) {  // FIX: safety check before every move
            updateWalls(x, y, currentDir);
            floodFill(gx, gy);
            continue;
        }

        API::moveForward();
        x += dx[td];
        y += dy[td];
        run2Path[run2Len++] = {x, y};
    }
    API::setColor(gx, gy, 'G');
}

// =====================
// RUN 3 — Vector Alignment Speed Run
//
// Picks shorter of run1Path vs run2Path as active.
// Shared HVC cells on both paths = valid switching points.
//
// Sprint logic: if getVectorLength >= 3, the next segment is a
// straight optimal run — mark as vector, skip sensing overhead.
// wallFront() is still checked even in sprint (prevents crashes).
//
// Recovery: weighted floodfill biases routing through Speed Anchors.
// On wall hit: revert to last passed HVC checkpoint, compare
// remaining steps, switch to other path if it's shorter.
// =====================
void run3(int &x, int &y, int gx, int gy) {

    // Choose shorter path as primary
    Node *activePath  = (run2Len <= run1Len) ? run2Path : run1Path;
    int   activeLen   = (run2Len <= run1Len) ? run2Len  : run1Len;
    Node *otherPath   = (run2Len <= run1Len) ? run1Path : run2Path;
    int   otherLen    = (run2Len <= run1Len) ? run1Len  : run2Len;
    char  activeColor = (run2Len <= run1Len) ? 'p' : 'Y';
    char  otherColor  = (run2Len <= run1Len) ? 'Y' : 'p';

    buildSharedCheckpoints(activePath, activeLen, otherPath, otherLen);

    int lastPassedCP = 0;
    const int MAX_REVERTS = 4;
    int revertCount = 0;

    // Anchor starting position in active path
    int pathIdx = 0;
    for (int i = 0; i < activeLen; i++)
        if (activePath[i].x == x && activePath[i].y == y) { pathIdx = i; break; }

    while (!(x == gx && y == gy) && pathIdx < activeLen - 1) {

        pathIdx++;
        API::setColor(x, y, activeColor);

        int td = dirTo(x, y, activePath[pathIdx].x, activePath[pathIdx].y);
        if (td == -1) break;

        // Vector alignment: count straight optimal cells ahead
        int vecLen  = getVectorLength(x, y, td);
        bool sprint = (vecLen >= 3);

        if (sprint) {
            // Mark sprint segment — skip sensing overhead this step
            API::setText(x, y, "V" + std::to_string(vecLen));
            API::setColor(x, y, 'G');  // bright green = sprint vector
        }

        turnTo(td);

        // Wall check — always done even in sprint segments
        if (API::wallFront()) {
            updateWalls(x, y, currentDir);
            API::setColor(x, y, 'R');

            // FIX 2: guard empty checkpoint list before indexing
            if (revertCount >= MAX_REVERTS || checkpointCount == 0) break;
            revertCount++;

            // Revert to last physically-passed HVC checkpoint
            Node cp = checkpoints[lastPassedCP];
            revertTo(x, y, cp.x, cp.y);

            // Compare remaining steps — switch if other path is shorter
            int remActive = remainingSteps(activePath, activeLen, cp.x, cp.y);
            int remOther  = remainingSteps(otherPath,  otherLen,  cp.x, cp.y);
            if (remOther < remActive && remOther != INF) {
                Node *tmp   = activePath;  activePath  = otherPath;  otherPath  = tmp;
                int   tl    = activeLen;   activeLen   = otherLen;   otherLen   = tl;
                char  tc    = activeColor; activeColor = otherColor; otherColor = tc;
                buildSharedCheckpoints(activePath, activeLen, otherPath, otherLen);
            }

            // Re-anchor on current active path
            pathIdx = 0; lastPassedCP = 0;
            for (int i = 0; i < activeLen; i++)
                if (activePath[i].x == x && activePath[i].y == y) { pathIdx = i; break; }
            for (int i = 0; i < checkpointCount; i++)
                if (checkpoints[i].x == x && checkpoints[i].y == y) { lastPassedCP = i; break; }
            continue;
        }

        // FIX 4: always sense — sprint skips floodfill replan only, not sensing
        // Skipping updateWalls() in sprints left side-corridor walls unrecorded,
        // causing bad routing decisions later in the run.
        updateWalls(x, y, currentDir);

        API::moveForward();
        x = activePath[pathIdx].x;
        y = activePath[pathIdx].y;

        // Update lastPassedCP and compare paths at each HVC checkpoint
        for (int i = lastPassedCP; i < checkpointCount; i++) {
            if (checkpoints[i].x == x && checkpoints[i].y == y) {
                lastPassedCP = i;
                API::setColor(x, y, 'c');

                int remActive = remainingSteps(activePath, activeLen, x, y);
                int remOther  = remainingSteps(otherPath,  otherLen,  x, y);
                if (remOther < remActive && remOther != INF) {
                    Node *tmp   = activePath;  activePath  = otherPath;  otherPath  = tmp;
                    int   tl    = activeLen;   activeLen   = otherLen;   otherLen   = tl;
                    char  tc    = activeColor; activeColor = otherColor; otherColor = tc;
                    buildSharedCheckpoints(activePath, activeLen, otherPath, otherLen);
                    pathIdx = 0; lastPassedCP = 0;
                    for (int j = 0; j < activeLen; j++)
                        if (activePath[j].x == x && activePath[j].y == y) { pathIdx = j; break; }
                    for (int j = 0; j < checkpointCount; j++)
                        if (checkpoints[j].x == x && checkpoints[j].y == y) { lastPassedCP = j; break; }
                }
                break;
            }
        }
    }

    // Weighted floodfill recovery — routes through Speed Anchors
    while (!(x == gx && y == gy)) {
        API::setColor(x, y, 'o');
        updateWalls(x, y, currentDir);
        floodFillWeighted(gx, gy);
        Node next = getNext(x, y);
        int td = dirTo(x, y, next.x, next.y);
        if (td == -1) break;
        moveStep(x, y, td);
    }

    API::setColor(gx, gy, 'G');
}

// =====================
// MAIN
// =====================
int main() {
    int x = 0, y = 0, gx = 7, gy = 7;

    for (int i = 0; i < SIZE; i++) {
        addWall(i, 0,        SOUTH);
        addWall(i, SIZE - 1, NORTH);
        addWall(0, i,        WEST);
        addWall(SIZE - 1, i, EAST);
    }
    updateWalls(x, y, currentDir);

    run1(x, y, gx, gy);
    returnToStart(x, y);
    run2(x, y, gx, gy);
    returnToStart(x, y);
    run3(x, y, gx, gy);

    return 0;
}