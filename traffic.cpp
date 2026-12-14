// 3D Traffic Simulator (OpenGL / freeglut)
// Endless road grid with AI traffic, signals, licence points and challans.
// Algorithms: DDA (lane markings), Bresenham (road edges), Flood Fill (car billboard).
// Build and controls: see README.md

#include <GL/freeglut.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <vector>
#include <queue>
#include <string>
#include <algorithm>

using namespace std;

// ---- CONSTANTS ----

const int   WINDOW_WIDTH  = 1100;
const int   WINDOW_HEIGHT = 750;

const float PI = 3.14159265f;

const float ROAD1        = -30.0f;
const float ROAD2        =  30.0f;
const float ROAD_PERIOD  =  60.0f;
const float ROAD_WIDTH   =  6.0f;
const float HALF_ROAD    =  3.0f;
const float LANE_OFFSET  =  1.5f;

const float CAR_MARGIN   =  0.8f;

const int   DRAW_RANGE   =  3;

const float STOP_LINE_DIST   = 3.6f;
const float STOP_CENTER_DIST = STOP_LINE_DIST + 1.4f;

// Player car physics (units per second)
const float MAX_SPEED   = 16.0f;
const float MAX_REVERSE =  5.0f;
const float PLAYER_ACCEL =  9.0f;
const float BRAKE_FORCE = 20.0f;
const float COAST_DRAG  =  3.0f;
const float HANDBRAKE   = 24.0f;
const float CAR_RADIUS  =  1.1f;

// AI car behaviour
const float AI_ACCEL    = 4.0f;
const float AI_DECEL    = 5.0f;
const float AI_BRAKE    = 10.0f;
const float CAR_SPACING = 2.9f;
const float AI_WRAP     = 120.0f;

// ---------- Licence / challan rules (edit these to tune the game) ----------
const int   MAX_LICENCE_POINTS   = 12;

const int   FINE_RED_LIGHT       = 1000;   // Rs.
const int   POINTS_RED_LIGHT     = 2;

const int   FINE_COLLISION       = 500;    // hitting another vehicle
const int   POINTS_COLLISION     = 1;

const int   FINE_WRECK           = 1500;   // car destroyed (reckless driving)
const int   POINTS_WRECK         = 2;

const float MAX_DAMAGE           = 100.0f;
const float SMOKE_DAMAGE         = 50.0f;  // smoke starts above this

// Directions
enum Dir { EAST = 0, WEST = 1, SOUTH = 2, NORTH = 3 };

const float DIR_X[4]       = {  1.0f, -1.0f, 0.0f,   0.0f };
const float DIR_Z[4]       = {  0.0f,  0.0f, 1.0f,  -1.0f };
const float DIR_HEADING[4] = { 90.0f, 270.0f, 0.0f, 180.0f };

// ---- GLOBAL STATE ----

int winW = WINDOW_WIDTH;
int winH = WINDOW_HEIGHT;

bool keyDown[256];
bool specialDown[256];

bool  paused  = false;
int   lastTime = 0;
float simTime  = 0.0f;      // seconds of simulated driving (used in challans)

// ---------- Player ----------
struct Player
{
    float x, z;
    float heading;
    float speed;
    float steer;
    bool  braking;
    bool  reversing;
};

Player player;

const float START_X       = -28.5f;
const float START_Z       =  4.0f;
const float START_HEADING = 180.0f;

int   violations        = 0;
int   collisions        = 0;
float collisionCooldown = 0.0f;
bool  wasInside         = false;

// ---------- Licence / challan state ----------
struct Challan
{
    int    number;
    string offence;
    float  time;
    int    fine;
    int    points;
};

int   licencePoints = MAX_LICENCE_POINTS;
int   totalFines    = 0;
int   challanCount  = 0;
bool  suspended     = false;

vector<Challan> challanLog;       // most recent offences (max 5 kept)
Challan         lastChallan;
float           cardTimer = 0.0f; // challan card on screen

// ---------- Damage / crash effects ----------
float damage       = 0.0f;
bool  wreckPending = false;
float hazardTimer  = 0.0f;

float flashTimer = 0.0f;   // white camera flash
float redFlash   = 0.0f;   // red screen-edge flash
float shakeTimer = 0.0f;
float shakeMag   = 0.0f;
float slowTimer  = 0.0f;   // slow motion
float smokeTimer = 0.0f;

const float FLASH_TIME = 0.35f;
const float SHAKE_TIME = 0.45f;

// ---------- Camera ----------
int   camMode    = 0;
float camZoom    = 1.0f;
float camHeading = START_HEADING;

const char *camNames[4] = { "Chase", "Overview", "Top-down", "Driver" };

// ---------- Messages ----------
string messageText;
float  messageTimer = 0.0f;
float  messageR = 1, messageG = 1, messageB = 1;

// ---------- Signals ----------
int   signalPhase = 0;
float signalTimer = 0.0f;
const float PHASE_TIME[6] = { 8.0f, 2.0f, 1.5f, 8.0f, 2.0f, 1.5f };

// 0 = red, 1 = yellow, 2 = green
void getSignalStates(int &ns, int &ew)
{
    switch (signalPhase)
    {
        case 0:  ns = 2; ew = 0; break;
        case 1:  ns = 1; ew = 0; break;
        case 2:  ns = 0; ew = 0; break;
        case 3:  ns = 0; ew = 2; break;
        case 4:  ns = 0; ew = 1; break;
        default: ns = 0; ew = 0; break;
    }
}

int stateForDir(int dir)
{
    int ns, ew;
    getSignalStates(ns, ew);
    return (dir == EAST || dir == WEST) ? ew : ns;
}

// ---------- AI traffic ----------
struct AICar
{
    float x, z;
    int   dir;
    float speed, maxSpeed;
    float r, g, b;
    bool  braking;
    float stopTimer;     // > 0 : stopped after being hit by the player
};

vector<AICar> traffic;

// ---------- Particles (sparks and smoke) ----------
struct Particle
{
    float x, y, z;
    float vx, vy, vz;
    float life, maxLife;
    float size;
    float r, g, b;
    bool  smoke;
};

vector<Particle> particles;

// ---------- Static scene (display lists) ----------
GLuint tileList      = 0;
GLuint billboardList = 0;

// ---- SMALL HELPERS ----

float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

float frand(float a, float b)
{
    return a + (b - a) * (rand() / (float)RAND_MAX);
}

float wrap180(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

float deg2rad(float d)
{
    return d * PI / 180.0f;
}

int nearestRoadIndex(float v)
{
    return (int)floorf((v - ROAD1) / ROAD_PERIOD + 0.5f);
}

float nearestRoad(float v)
{
    return ROAD1 + nearestRoadIndex(v) * ROAD_PERIOD;
}

bool isOnRoad(float x, float z)
{
    return fabs(x - nearestRoad(x)) < HALF_ROAD ||
           fabs(z - nearestRoad(z)) < HALF_ROAD;
}

bool carOnRoad(float x, float z)
{
    float lim = HALF_ROAD - CAR_MARGIN;

    return fabs(x - nearestRoad(x)) <= lim ||
           fabs(z - nearestRoad(z)) <= lim;
}

void showMessage(const char *text, float r, float g, float b)
{
    messageText  = text;
    messageTimer = 2.0f;
    messageR = r;
    messageG = g;
    messageB = b;
}

float blockRand(int bi, int bj, int k)
{
    unsigned int h = (unsigned int)(bi * 73856093) ^
                     (unsigned int)(bj * 19349663) ^
                     (unsigned int)(k  * 83492791);

    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;

    return (h & 0xFFFF) / 65535.0f;
}

// ---- DDA ALGORITHM ----

void DDA(float x1, float z1, float x2, float z2, float y, float dotSize)
{
    float dx = x2 - x1;
    float dz = z2 - z1;

    float length = max(fabs(dx), fabs(dz));

    int steps = (int)ceil(length / (dotSize * 0.5f));
    if (steps < 1)
        steps = 1;

    float xIncrement = dx / steps;
    float zIncrement = dz / steps;

    float x = x1;
    float z = z1;
    float h = dotSize * 0.5f;

    glBegin(GL_QUADS);

    for (int i = 0; i <= steps; i++)
    {
        glNormal3f(0, 1, 0);
        glVertex3f(x - h, y, z - h);
        glVertex3f(x - h, y, z + h);
        glVertex3f(x + h, y, z + h);
        glVertex3f(x + h, y, z - h);

        x += xIncrement;
        z += zIncrement;
    }

    glEnd();
}

// ---- BRESENHAM ALGORITHM ----

typedef pair<int, int> IPoint;

vector<IPoint> bresenhamPoints(int x1, int y1, int x2, int y2)
{
    vector<IPoint> pts;

    int dx = abs(x2 - x1);
    int dy = abs(y2 - y1);

    int sx = (x1 < x2) ? 1 : -1;
    int sy = (y1 < y2) ? 1 : -1;

    int error = dx - dy;

    while (true)
    {
        pts.push_back(make_pair(x1, y1));

        if (x1 == x2 && y1 == y2)
            break;

        int e2 = 2 * error;

        if (e2 > -dy)
        {
            error -= dy;
            x1 += sx;
        }

        if (e2 < dx)
        {
            error += dx;
            y1 += sy;
        }
    }

    return pts;
}

const int BRES_RES = 10;

void Bresenham(float x1, float z1, float x2, float z2, float y, float dotSize)
{
    vector<IPoint> pts = bresenhamPoints(
        (int)floor(x1 * BRES_RES + 0.5f),
        (int)floor(z1 * BRES_RES + 0.5f),
        (int)floor(x2 * BRES_RES + 0.5f),
        (int)floor(z2 * BRES_RES + 0.5f));

    float h = dotSize * 0.5f;

    glBegin(GL_QUADS);

    for (size_t i = 0; i < pts.size(); i++)
    {
        float x = pts[i].first  / (float)BRES_RES;
        float z = pts[i].second / (float)BRES_RES;

        glNormal3f(0, 1, 0);
        glVertex3f(x - h, y, z - h);
        glVertex3f(x - h, y, z + h);
        glVertex3f(x + h, y, z + h);
        glVertex3f(x + h, y, z - h);
    }

    glEnd();
}

// ---- FLOOD FILL ----

const int FILL_W = 28;
const int FILL_H = 14;

int fillGrid[FILL_W][FILL_H];

void FloodFill(int x, int y, int oldColor, int newColor)
{
    if (oldColor == newColor)
        return;

    if (x < 0 || x >= FILL_W || y < 0 || y >= FILL_H)
        return;

    if (fillGrid[x][y] != oldColor)
        return;

    queue<pair<int, int> > q;

    q.push(make_pair(x, y));
    fillGrid[x][y] = newColor;

    const int ddx[4] = { 1, -1, 0, 0 };
    const int ddy[4] = { 0, 0, 1, -1 };

    while (!q.empty())
    {
        int cx = q.front().first;
        int cy = q.front().second;
        q.pop();

        for (int k = 0; k < 4; k++)
        {
            int nx = cx + ddx[k];
            int ny = cy + ddy[k];

            if (nx >= 0 && nx < FILL_W && ny >= 0 && ny < FILL_H &&
                fillGrid[nx][ny] == oldColor)
            {
                fillGrid[nx][ny] = newColor;
                q.push(make_pair(nx, ny));
            }
        }
    }
}

void gridLine(int x1, int y1, int x2, int y2)
{
    vector<IPoint> pts = bresenhamPoints(x1, y1, x2, y2);

    for (size_t i = 0; i < pts.size(); i++)
    {
        int x = pts[i].first;
        int y = pts[i].second;

        if (x >= 0 && x < FILL_W && y >= 0 && y < FILL_H)
            fillGrid[x][y] = 1;
    }
}

void createFillShape()
{
    for (int i = 0; i < FILL_W; i++)
        for (int j = 0; j < FILL_H; j++)
            fillGrid[i][j] = 0;

    gridLine(2, 3, 25, 3);
    gridLine(25, 3, 26, 7);
    gridLine(26, 7, 22, 8);
    gridLine(22, 8, 18, 12);
    gridLine(18, 12, 9, 12);
    gridLine(9, 12, 6, 8);
    gridLine(6, 8, 2, 7);
    gridLine(2, 7, 2, 3);

    gridLine(10, 8, 17, 8);
    gridLine(17, 8, 16, 11);
    gridLine(16, 11, 11, 11);
    gridLine(11, 11, 10, 8);

    FloodFill(14, 5, 0, 2);
    FloodFill(13, 9, 0, 3);
}

// ---- PRIMITIVES ----

void drawCube(float x, float y, float z, float sx, float sy, float sz)
{
    glPushMatrix();
    glTranslatef(x, y, z);
    glScalef(sx, sy, sz);
    glutSolidCube(1.0);
    glPopMatrix();
}

void drawGlowCube(float x, float y, float z,
                  float sx, float sy, float sz,
                  float r, float g, float b)
{
    glDisable(GL_LIGHTING);
    glColor3f(r, g, b);
    drawCube(x, y, z, sx, sy, sz);
    glEnable(GL_LIGHTING);
}

// ---- STATIC DISPLAY LISTS ----

void buildTileList()
{
    tileList = glGenLists(1);
    glNewList(tileList, GL_COMPILE);

    glDisable(GL_LIGHTING);

    const float armStart = HALF_ROAD;
    const float armEnd   = ROAD_PERIOD - HALF_ROAD;

    glColor3f(0.95f, 0.95f, 0.95f);

    for (int e = -1; e <= 1; e += 2)
    {
        float edge = e * HALF_ROAD;

        Bresenham(armStart, edge, armEnd, edge, 0.03f, 0.14f);
        Bresenham(edge, armStart, edge, armEnd, 0.03f, 0.14f);
    }

    glColor3f(1.0f, 0.85f, 0.1f);

    for (float x = armStart + 0.5f; x + 1.2f <= armEnd; x += 2.4f)
        DDA(x, 0.0f, x + 1.2f, 0.0f, 0.035f, 0.18f);

    for (float z = armStart + 0.5f; z + 1.2f <= armEnd; z += 2.4f)
        DDA(0.0f, z, 0.0f, z + 1.2f, 0.035f, 0.18f);

    glColor3f(1.0f, 1.0f, 1.0f);

    float d = STOP_LINE_DIST;

    DDA(-d,  0.2f, -d,  2.8f, 0.04f, 0.30f);
    DDA( d, -2.8f,  d, -0.2f, 0.04f, 0.30f);
    DDA(-2.8f, -d, -0.2f, -d, 0.04f, 0.30f);
    DDA( 0.2f,  d,  2.8f,  d, 0.04f, 0.30f);

    glEnable(GL_LIGHTING);

    glEndList();
}

void buildBillboardList()
{
    billboardList = glGenLists(1);
    glNewList(billboardList, GL_COMPILE);

    glDisable(GL_LIGHTING);

    createFillShape();

    float startX = -52.0f;
    float startZ = -3.5f;
    float cell   = 0.50f;

    glColor3f(0.38f, 0.38f, 0.40f);
    glBegin(GL_QUADS);
    glVertex3f(startX - 0.4f,                   0.01f, startZ - 0.4f);
    glVertex3f(startX + FILL_W * cell + 0.4f,   0.01f, startZ - 0.4f);
    glVertex3f(startX + FILL_W * cell + 0.4f,   0.01f, startZ + FILL_H * cell + 0.4f);
    glVertex3f(startX - 0.4f,                   0.01f, startZ + FILL_H * cell + 0.4f);
    glEnd();

    glBegin(GL_QUADS);

    for (int i = 0; i < FILL_W; i++)
    {
        for (int j = 0; j < FILL_H; j++)
        {
            int v = fillGrid[i][j];

            if (v == 0)
                continue;

            if (v == 1)      glColor3f(0.05f, 0.05f, 0.05f);
            else if (v == 2) glColor3f(0.10f, 0.40f, 1.00f);
            else             glColor3f(0.70f, 0.90f, 1.00f);

            float x0 = startX + i * cell;
            float z0 = startZ + (FILL_H - 1 - j) * cell;

            glVertex3f(x0,        0.02f, z0);
            glVertex3f(x0 + cell, 0.02f, z0);
            glVertex3f(x0 + cell, 0.02f, z0 + cell);
            glVertex3f(x0,        0.02f, z0 + cell);
        }
    }

    glEnd();

    glEnable(GL_LIGHTING);

    glEndList();
}

// ---- GROUND AND ROADS ----

void drawRoads()
{
    glColor3f(0.14f, 0.55f, 0.30f);
    drawCube(player.x, -0.35f, player.z, 800, 0.5f, 800);

    glColor3f(0.28f, 0.28f, 0.30f);

    float baseX = nearestRoad(player.x);
    float baseZ = nearestRoad(player.z);

    for (int i = -DRAW_RANGE; i <= DRAW_RANGE; i++)
    {
        drawCube(baseX + i * ROAD_PERIOD, -0.08f, player.z,
                 ROAD_WIDTH, 0.15f, 500);

        drawCube(player.x, -0.08f, baseZ + i * ROAD_PERIOD,
                 500, 0.15f, ROAD_WIDTH);
    }
}

// ---- SCENERY ----

void drawTree(float x, float z)
{
    glColor3f(0.40f, 0.26f, 0.12f);
    drawCube(x, 0.6f, z, 0.3f, 1.2f, 0.3f);

    glColor3f(0.10f, 0.45f, 0.15f);

    glPushMatrix();
    glTranslatef(x, 1.0f, z);
    glRotatef(-90, 1, 0, 0);
    glutSolidCone(0.95, 2.2, 14, 2);
    glPopMatrix();
}

void drawBuilding(float x, float z, float r, float h,
                  float cr, float cg, float cb, bool windows)
{
    float side = r * 1.4f;

    glColor3f(cr, cg, cb);
    drawCube(x, h * 0.5f, z, side, h, side);

    glColor3f(cr * 0.55f, cg * 0.55f, cb * 0.55f);
    drawCube(x, h + 0.1f, z, side + 0.2f, 0.2f, side + 0.2f);

    if (!windows)
        return;

    for (float wy = 1.0f; wy < h - 0.5f; wy += 1.3f)
    {
        for (int k = -1; k <= 1; k += 2)
        {
            drawGlowCube(x + k * side * 0.2f, wy, z + side * 0.505f,
                         side * 0.22f, 0.5f, 0.02f, 0.95f, 0.88f, 0.55f);

            drawGlowCube(x + side * 0.505f, wy, z + k * side * 0.2f,
                         0.02f, 0.5f, side * 0.22f, 0.95f, 0.88f, 0.55f);
        }
    }
}

void drawBlock(int bi, int bj, bool windows)
{
    if (bi == -1 && bj == 0)
        return;

    float cx = bi * ROAD_PERIOD;
    float cz = bj * ROAD_PERIOD;

    const float spots[3] = { -16.0f, 0.0f, 16.0f };

    for (int a = 0; a < 3; a++)
    {
        for (int b = 0; b < 3; b++)
        {
            int k = a * 3 + b;

            if (blockRand(bi, bj, k) < 0.15f)
                continue;

            float h  = 4.0f + 10.0f * blockRand(bi, bj, k + 10);
            float cr = 0.45f + 0.40f * blockRand(bi, bj, k + 20);
            float cg = 0.45f + 0.35f * blockRand(bi, bj, k + 30);
            float cb = 0.40f + 0.40f * blockRand(bi, bj, k + 40);

            drawBuilding(cx + spots[a], cz + spots[b], 3.5f, h,
                         cr, cg, cb, windows);
        }
    }

    const float tree[8][2] = { {  8,  8 }, { -8,  8 }, {  8, -8 }, { -8, -8 },
                               {  8,  0 }, { -8,  0 }, {  0,  8 }, {  0, -8 } };

    for (int t = 0; t < 8; t++)
    {
        if (blockRand(bi, bj, 50 + t) < 0.6f)
            drawTree(cx + tree[t][0], cz + tree[t][1]);
    }
}

// ---- TRAFFIC SIGNALS ----

void drawSignalLamp(float y, int side, bool lit,
                    float r, float g, float b)
{
    glPushMatrix();
    glTranslatef(0, y, side * 0.26f);

    glDisable(GL_LIGHTING);

    if (lit)
        glColor3f(r, g, b);
    else
        glColor3f(r * 0.20f, g * 0.20f, b * 0.20f);

    glutSolidSphere(0.24, 10, 10);

    glEnable(GL_LIGHTING);
    glPopMatrix();
}

void drawSignal(float x, float z, int direction, int state)
{
    glColor3f(0.35f, 0.35f, 0.35f);
    drawCube(x, 0.05f, z, 0.7f, 0.1f, 0.7f);

    glColor3f(0.55f, 0.55f, 0.55f);
    drawCube(x, 1.0f, z, 0.18f, 2.0f, 0.18f);

    glPushMatrix();
    glTranslatef(x, 0, z);

    if (direction == 1)
        glRotatef(90, 0, 1, 0);

    glColor3f(0.04f, 0.04f, 0.04f);
    drawCube(0, 2.6f, 0, 0.8f, 2.0f, 0.45f);

    for (int side = -1; side <= 1; side += 2)
    {
        drawSignalLamp(3.2f, side, state == 0, 1.0f, 0.05f, 0.05f);
        drawSignalLamp(2.6f, side, state == 1, 1.0f, 0.80f, 0.00f);
        drawSignalLamp(2.0f, side, state == 2, 0.0f, 1.0f, 0.15f);
    }

    glPopMatrix();
}

void drawIntersection(float cx, float cz)
{
    int ns, ew;
    getSignalStates(ns, ew);

    drawSignal(cx - 4.0f, cz - 4.0f, 0, ns);
    drawSignal(cx + 4.0f, cz + 4.0f, 0, ns);

    drawSignal(cx - 4.0f, cz + 4.0f, 1, ew);
    drawSignal(cx + 4.0f, cz - 4.0f, 1, ew);
}

// ---- CAR MODEL ----
// Local +z is the front of the car.

void drawCar(float x, float z, float heading,
             float r, float g, float b,
             bool braking, bool reversing, float steerDeg, bool hazard)
{
    glPushMatrix();

    glTranslatef(x, 0.4f, z);
    glRotatef(heading, 0, 1, 0);

    glColor3f(r, g, b);
    drawCube(0, 0, 0, 1.5f, 0.45f, 2.4f);

    glColor3f(r * 0.65f, g * 0.65f, b * 0.65f);
    drawCube(0, 0.42f, -0.1f, 1.05f, 0.4f, 1.2f);

    glColor3f(0.10f, 0.16f, 0.22f);
    drawCube(0, 0.42f,  0.50f, 0.95f, 0.30f, 0.05f);
    drawCube(0, 0.42f, -0.70f, 0.95f, 0.30f, 0.05f);
    drawCube( 0.53f, 0.42f, -0.1f, 0.05f, 0.28f, 0.90f);
    drawCube(-0.53f, 0.42f, -0.1f, 0.05f, 0.28f, 0.90f);

    glColor3f(0.02f, 0.02f, 0.02f);

    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sz = -1; sz <= 1; sz += 2)
        {
            glPushMatrix();

            glTranslatef(sx * 0.82f, -0.06f, sz * 0.75f);

            if (sz > 0)
                glRotatef(steerDeg, 0, 1, 0);

            glRotatef(90, 0, 1, 0);
            glutSolidTorus(0.12, 0.22, 10, 14);

            glPopMatrix();
        }
    }

    // Headlights
    drawGlowCube( 0.50f, 0.05f, 1.21f, 0.30f, 0.14f, 0.05f, 1.0f, 0.95f, 0.70f);
    drawGlowCube(-0.50f, 0.05f, 1.21f, 0.30f, 0.14f, 0.05f, 1.0f, 0.95f, 0.70f);

    // Tail lights
    if (braking)
    {
        drawGlowCube( 0.55f, 0.05f, -1.21f, 0.30f, 0.14f, 0.05f, 1.0f, 0.05f, 0.05f);
        drawGlowCube(-0.55f, 0.05f, -1.21f, 0.30f, 0.14f, 0.05f, 1.0f, 0.05f, 0.05f);
    }
    else
    {
        drawGlowCube( 0.55f, 0.05f, -1.21f, 0.30f, 0.14f, 0.05f, 0.45f, 0.03f, 0.03f);
        drawGlowCube(-0.55f, 0.05f, -1.21f, 0.30f, 0.14f, 0.05f, 0.45f, 0.03f, 0.03f);
    }

    // Reverse lights
    if (reversing)
    {
        drawGlowCube( 0.20f, 0.05f, -1.22f, 0.14f, 0.12f, 0.05f, 1.0f, 1.0f, 1.0f);
        drawGlowCube(-0.20f, 0.05f, -1.22f, 0.14f, 0.12f, 0.05f, 1.0f, 1.0f, 1.0f);
    }

    // Hazard lights: orange blinkers on all four corners
    if (hazard && fmodf(simTime * 3.0f, 1.0f) < 0.5f)
    {
        for (int sx = -1; sx <= 1; sx += 2)
        {
            drawGlowCube(sx * 0.72f, 0.12f,  1.18f, 0.18f, 0.16f, 0.12f, 1.0f, 0.6f, 0.0f);
            drawGlowCube(sx * 0.72f, 0.12f, -1.18f, 0.18f, 0.16f, 0.12f, 1.0f, 0.6f, 0.0f);
        }
    }

    glPopMatrix();
}

// ---- PARTICLES  (sparks on impact, smoke from a damaged car) ----

void spawnSparks(float x, float z, int count)
{
    for (int i = 0; i < count && particles.size() < 500; i++)
    {
        Particle p;

        p.x = x;
        p.y = frand(0.3f, 0.8f);
        p.z = z;

        p.vx = frand(-5.0f, 5.0f);
        p.vy = frand(1.5f, 6.0f);
        p.vz = frand(-5.0f, 5.0f);

        p.maxLife = frand(0.35f, 0.8f);
        p.life    = p.maxLife;
        p.size    = frand(0.06f, 0.13f);

        p.r = 1.0f;
        p.g = frand(0.55f, 0.95f);
        p.b = 0.1f;

        p.smoke = false;

        particles.push_back(p);
    }
}

void spawnSmoke(float x, float z, float dmg)
{
    if (particles.size() >= 500)
        return;

    Particle p;

    p.x = x + frand(-0.15f, 0.15f);
    p.y = 0.9f;
    p.z = z + frand(-0.15f, 0.15f);

    p.vx = frand(-0.3f, 0.3f);
    p.vy = frand(1.0f, 1.8f);
    p.vz = frand(-0.3f, 0.3f);

    p.maxLife = frand(0.9f, 1.5f);
    p.life    = p.maxLife;
    p.size    = 0.25f;

    float shade = (dmg > 80.0f) ? 0.10f : 0.38f;   // darker smoke when badly hurt

    p.r = shade;
    p.g = shade;
    p.b = shade;

    p.smoke = true;

    particles.push_back(p);
}

void updateParticles(float dt)
{
    size_t keep = 0;

    for (size_t i = 0; i < particles.size(); i++)
    {
        Particle p = particles[i];

        p.life -= dt;

        if (p.life <= 0.0f)
            continue;

        p.x += p.vx * dt;
        p.y += p.vy * dt;
        p.z += p.vz * dt;

        if (p.smoke)
        {
            p.size += 0.8f * dt;
        }
        else
        {
            p.vy -= 9.0f * dt;

            if (p.y < 0.03f)
            {
                p.y  = 0.03f;
                p.vy = -p.vy * 0.3f;
                p.vx *= 0.6f;
                p.vz *= 0.6f;
            }
        }

        particles[keep++] = p;
    }

    particles.resize(keep);
}

void drawParticles()
{
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    for (size_t i = 0; i < particles.size(); i++)
    {
        const Particle &p = particles[i];

        float a = p.life / p.maxLife;

        if (p.smoke)
            a *= 0.6f;

        glColor4f(p.r, p.g, p.b, a);
        drawCube(p.x, p.y, p.z, p.size, p.size, p.size);
    }

    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}

// ---- LICENCE, CHALLAN AND CRASH HANDLING ----

void formatTime(float t, char *buf, size_t n)
{
    int s = (int)t;
    snprintf(buf, n, "%02d:%02d", s / 60, s % 60);
}

// Issues a challan: adds the fine, deducts licence points, logs it and shows
// the challan card.  cameraFlash = true for traffic-camera offences.
void issueChallan(const char *offence, int fine, int points, bool cameraFlash)
{
    if (suspended)
        return;

    challanCount++;
    totalFines += fine;

    licencePoints -= points;
    if (licencePoints < 0)
        licencePoints = 0;

    Challan c;
    c.number  = challanCount;
    c.offence = offence;
    c.time    = simTime;
    c.fine    = fine;
    c.points  = points;

    lastChallan = c;
    cardTimer   = 5.0f;

    challanLog.push_back(c);
    if (challanLog.size() > 5)
        challanLog.erase(challanLog.begin());

    if (cameraFlash)
        flashTimer = FLASH_TIME;

    if (licencePoints <= 0)
    {
        suspended = true;
        showMessage("LICENCE SUSPENDED!", 1.0f, 0.2f, 0.2f);
    }
}

// Called for every impact. withCar = true when another vehicle was hit.
void registerImpact(float impactSpeed, bool withCar, float hitX, float hitZ)
{
    if (collisionCooldown > 0.0f || impactSpeed <= 2.0f)
        return;

    collisions++;
    collisionCooldown = 1.0f;

    // damage grows with impact speed (hitting a car hurts more)
    damage += impactSpeed * (withCar ? 2.5f : 1.8f);

    // feedback: shake, red flash, sparks, hazard lights
    shakeMag   = clampf(impactSpeed * 0.035f, 0.10f, 0.60f);
    shakeTimer = SHAKE_TIME;
    redFlash   = 0.85f;
    hazardTimer = 4.0f;

    spawnSparks(hitX, hitZ, 14 + (int)(impactSpeed * 1.5f));

    if (impactSpeed > 8.0f)
        slowTimer = 0.6f;                       // slow-motion on a hard hit

    if (withCar)
    {
        showMessage("COLLISION!", 1.0f, 0.55f, 0.1f);
        issueChallan("Collision with vehicle", FINE_COLLISION, POINTS_COLLISION, false);
    }
    else
    {
        showMessage("CRASH!", 1.0f, 0.55f, 0.1f);
    }

    if (damage >= MAX_DAMAGE)
    {
        damage = MAX_DAMAGE;
        wreckPending = true;
    }
}

// ---- PLAYER LOGIC ----

void resetPlayer()
{
    player.x         = START_X;
    player.z         = START_Z;
    player.heading   = START_HEADING;
    player.speed     = 0.0f;
    player.steer     = 0.0f;
    player.braking   = false;
    player.reversing = false;

    camHeading = START_HEADING;

    wasInside = false;
}

// Complete restart: car, licence, fines, damage, effects
void fullReset()
{
    resetPlayer();

    violations = 0;
    collisions = 0;
    collisionCooldown = 0.0f;

    licencePoints = MAX_LICENCE_POINTS;
    totalFines    = 0;
    challanCount  = 0;
    suspended     = false;
    challanLog.clear();
    cardTimer     = 0.0f;

    damage       = 0.0f;
    wreckPending = false;
    hazardTimer  = 0.0f;
    flashTimer   = 0.0f;
    redFlash     = 0.0f;
    shakeTimer   = 0.0f;
    slowTimer    = 0.0f;
    smokeTimer   = 0.0f;

    particles.clear();

    messageTimer = 0.0f;
}

bool inputAccelerate() { return keyDown['w'] || specialDown[GLUT_KEY_UP];    }
bool inputBrake()      { return keyDown['s'] || specialDown[GLUT_KEY_DOWN];  }
bool inputLeft()       { return keyDown['a'] || specialDown[GLUT_KEY_LEFT];  }
bool inputRight()      { return keyDown['d'] || specialDown[GLUT_KEY_RIGHT]; }
bool inputHandbrake()  { return keyDown[' '];                                }

void checkRedLights()
{
    float h  = deg2rad(player.heading);
    float fx = sin(h);
    float fz = cos(h);

    float frontX = player.x + fx * 1.2f;
    float frontZ = player.z + fz * 1.2f;

    float ix = nearestRoad(frontX);
    float iz = nearestRoad(frontZ);

    bool inside = fabs(frontX - ix) < HALF_ROAD &&
                  fabs(frontZ - iz) < HALF_ROAD;

    if (inside && !wasInside && player.speed > 0.5f)
    {
        int ns, ew;
        getSignalStates(ns, ew);

        bool eastWest = fabs(fx) > fabs(fz);
        int  state    = eastWest ? ew : ns;

        if (state == 0)
        {
            violations++;

            issueChallan(eastWest ? "Red light jumped (E-W road)"
                                  : "Red light jumped (N-S road)",
                         FINE_RED_LIGHT, POINTS_RED_LIGHT, true);

            if (!suspended)
                showMessage("RED LIGHT VIOLATION!", 1.0f, 0.2f, 0.2f);
        }
    }

    wasInside = inside;
}

void updatePlayer(float dt)
{
    bool onRoad = isOnRoad(player.x, player.z);

    // A suspended driver loses control: the car just brakes to a stop
    bool accel = !suspended && inputAccelerate();
    bool brake = !suspended && inputBrake();
    bool hand  = suspended || inputHandbrake();

    player.braking = false;

    // ---------- Throttle / brake ----------
    if (accel && !brake)
    {
        if (player.speed < -0.1f)
        {
            player.speed += BRAKE_FORCE * dt;
            player.braking = true;
        }
        else
        {
            float taper = 1.0f - clampf(player.speed / (MAX_SPEED * 1.15f), 0.0f, 1.0f);
            player.speed += PLAYER_ACCEL * taper * dt;
        }
    }
    else if (brake && !accel)
    {
        if (player.speed > 0.1f)
        {
            player.speed -= BRAKE_FORCE * dt;
            player.braking = true;
        }
        else
        {
            player.speed -= PLAYER_ACCEL * 0.6f * dt;
        }
    }
    else
    {
        if (player.speed > 0.0f)
            player.speed = max(0.0f, player.speed - COAST_DRAG * dt);
        else
            player.speed = min(0.0f, player.speed + COAST_DRAG * dt);
    }

    // ---------- Handbrake ----------
    if (hand)
    {
        player.braking = true;

        if (player.speed > 0.0f)
            player.speed = max(0.0f, player.speed - HANDBRAKE * dt);
        else
            player.speed = min(0.0f, player.speed + HANDBRAKE * dt);
    }

    // ---------- Speed limits ----------
    float limit = onRoad ? MAX_SPEED : MAX_SPEED * 0.4f;

    // a badly damaged car cannot reach full speed
    limit *= (1.0f - 0.35f * (damage / MAX_DAMAGE));

    if (player.speed > limit)
        player.speed = max(limit, player.speed - 14.0f * dt);

    if (player.speed < -MAX_REVERSE)
        player.speed = -MAX_REVERSE;

    player.reversing = (player.speed < -0.3f);

    // ---------- Steering ----------
    float steerTarget = 0.0f;

    if (!suspended && inputLeft())  steerTarget += 1.0f;
    if (!suspended && inputRight()) steerTarget -= 1.0f;

    player.steer += (steerTarget - player.steer) * min(1.0f, 7.0f * dt);

    float speedFactor = min(1.0f, fabs(player.speed) / 3.5f);
    float highSpeed   = 1.0f / (1.0f + fabs(player.speed) / MAX_SPEED * 1.2f);

    float turnRate = 75.0f * speedFactor * highSpeed;

    if (hand && !suspended && fabs(player.speed) > 3.0f)
        turnRate *= 1.6f;

    float dirSign = (player.speed >= 0.0f) ? 1.0f : -1.0f;

    player.heading += player.steer * turnRate * dirSign * dt;

    if (player.heading > 360.0f) player.heading -= 360.0f;
    if (player.heading < 0.0f)   player.heading += 360.0f;

    // ---------- Move (confined to the road) ----------
    float h  = deg2rad(player.heading);
    float vx = sin(h) * player.speed;
    float vz = cos(h) * player.speed;

    float nx = player.x + vx * dt;
    float nz = player.z + vz * dt;

    float blockedSq = 0.0f;

    if (carOnRoad(nx, player.z))
        player.x = nx;
    else
        blockedSq += vx * vx;

    if (carOnRoad(player.x, nz))
        player.z = nz;
    else
        blockedSq += vz * vz;

    if (blockedSq > 0.0f)
    {
        float blockedSpeed = sqrt(blockedSq);

        // hit point: just in front of the bumper
        registerImpact(blockedSpeed, false,
                       player.x + sin(h) * 1.2f * (player.speed >= 0 ? 1 : -1),
                       player.z + cos(h) * 1.2f * (player.speed >= 0 ? 1 : -1));

        float frac = blockedSpeed / max(fabs(player.speed), 0.01f);
        player.speed *= (1.0f - 0.3f * clampf(frac, 0.0f, 1.0f));
    }

    // ---------- AI car collisions ----------
    for (size_t i = 0; i < traffic.size(); i++)
    {
        float dx = player.x - traffic[i].x;
        float dz = player.z - traffic[i].z;

        float d    = sqrt(dx * dx + dz * dz);
        float minD = CAR_RADIUS * 2.0f;

        if (d < minD && d > 0.0001f)
        {
            float nxn = dx / d;
            float nzn = dz / d;

            float px = player.x + nxn * (minD - d) * 0.6f;
            float pz = player.z + nzn * (minD - d) * 0.6f;

            if (carOnRoad(px, player.z)) player.x = px;
            if (carOnRoad(player.x, pz)) player.z = pz;

            traffic[i].x -= nxn * (minD - d) * 0.4f;
            traffic[i].z -= nzn * (minD - d) * 0.4f;

            // contact point = midway between the two cars
            registerImpact(fabs(player.speed), true,
                           (player.x + traffic[i].x) * 0.5f,
                           (player.z + traffic[i].z) * 0.5f);

            player.speed     *= 0.5f;
            traffic[i].speed *= 0.5f;

            // the car that was hit stops for a few seconds
            traffic[i].stopTimer = 2.5f;
        }
    }

    if (collisionCooldown > 0.0f)
        collisionCooldown -= dt;

    // ---------- Smoke from a badly damaged car ----------
    if (damage > SMOKE_DAMAGE)
    {
        smokeTimer -= dt;

        if (smokeTimer <= 0.0f)
        {
            smokeTimer = (damage > 80.0f) ? 0.04f : 0.09f;
            spawnSmoke(player.x + sin(h) * 0.9f, player.z + cos(h) * 0.9f, damage);
        }
    }

    // ---------- Hazard lights ----------
    if (hazardTimer > 0.0f)
        hazardTimer -= dt;

    checkRedLights();

    // ---------- Car wrecked: penalty and respawn ----------
    if (wreckPending)
    {
        wreckPending = false;

        spawnSparks(player.x, player.z, 40);

        issueChallan("Car wrecked (reckless driving)", FINE_WRECK, POINTS_WRECK, false);

        if (!suspended)
            showMessage("CAR WRECKED - RESPAWNING", 1.0f, 0.3f, 0.1f);

        resetPlayer();
        damage      = 0.0f;
        hazardTimer = 0.0f;
    }
}

// ---- AI TRAFFIC ----

AICar makeAI(int dir, float roadCoord, float along, float maxSpeed,
             float r, float g, float b)
{
    AICar c;

    c.dir       = dir;
    c.maxSpeed  = maxSpeed;
    c.speed     = maxSpeed;
    c.r = r; c.g = g; c.b = b;
    c.braking   = false;
    c.stopTimer = 0.0f;

    switch (dir)
    {
        case EAST:  c.x = along;                    c.z = roadCoord + LANE_OFFSET; break;
        case WEST:  c.x = along;                    c.z = roadCoord - LANE_OFFSET; break;
        case SOUTH: c.x = roadCoord - LANE_OFFSET;  c.z = along;                   break;
        default:    c.x = roadCoord + LANE_OFFSET;  c.z = along;                   break;
    }

    return c;
}

void spawnTraffic()
{
    traffic.clear();

    traffic.push_back(makeAI(EAST,  ROAD1, -70.0f,  8.0f, 0.85f, 0.10f, 0.10f));
    traffic.push_back(makeAI(EAST,  ROAD1,  30.0f,  7.5f, 0.90f, 0.40f, 0.10f));
    traffic.push_back(makeAI(WEST,  ROAD1,  60.0f,  7.0f, 0.95f, 0.55f, 0.05f));
    traffic.push_back(makeAI(WEST,  ROAD1, -40.0f,  8.0f, 0.30f, 0.30f, 0.90f));
    traffic.push_back(makeAI(EAST,  ROAD2, -10.0f,  9.0f, 0.60f, 0.20f, 0.80f));
    traffic.push_back(makeAI(WEST,  ROAD2,  70.0f,  8.0f, 0.10f, 0.70f, 0.80f));
    traffic.push_back(makeAI(WEST,  ROAD2, -60.0f,  7.5f, 0.70f, 0.70f, 0.20f));

    traffic.push_back(makeAI(SOUTH, ROAD1, -70.0f,  7.5f, 0.90f, 0.90f, 0.15f));
    traffic.push_back(makeAI(SOUTH, ROAD1,  40.0f,  8.0f, 0.15f, 0.70f, 0.30f));
    traffic.push_back(makeAI(NORTH, ROAD1,  80.0f,  8.0f, 0.95f, 0.95f, 0.95f));
    traffic.push_back(makeAI(NORTH, ROAD1, -60.0f,  9.0f, 0.20f, 0.80f, 0.60f));
    traffic.push_back(makeAI(SOUTH, ROAD2, -50.0f,  8.5f, 0.75f, 0.35f, 0.55f));
    traffic.push_back(makeAI(NORTH, ROAD2,  50.0f,  7.0f, 0.60f, 0.60f, 0.10f));
    traffic.push_back(makeAI(NORTH, ROAD2, -20.0f,  8.0f, 0.40f, 0.20f, 0.60f));

    traffic.push_back(makeAI(EAST,  ROAD2 + ROAD_PERIOD, -50.0f, 8.5f, 0.90f, 0.60f, 0.10f));
    traffic.push_back(makeAI(WEST,  ROAD1 - ROAD_PERIOD,  40.0f, 7.5f, 0.20f, 0.50f, 0.90f));
    traffic.push_back(makeAI(SOUTH, ROAD2 + ROAD_PERIOD, -40.0f, 8.0f, 0.70f, 0.30f, 0.30f));
    traffic.push_back(makeAI(NORTH, ROAD1 - ROAD_PERIOD,  40.0f, 9.0f, 0.30f, 0.80f, 0.40f));
}

float obstacleLimit(const AICar &c, float ox, float oz)
{
    float fx = DIR_X[c.dir];
    float fz = DIR_Z[c.dir];

    float rx = ox - c.x;
    float rz = oz - c.z;

    float ahead = rx * fx + rz * fz;
    float lat   = fabs(rx * fz - rz * fx);

    if (ahead <= 0.0f || ahead > 16.0f || lat > 1.6f)
        return 1.0e9f;

    float gap = ahead - CAR_SPACING;

    if (gap <= 0.3f)
        return 0.0f;

    return sqrt(2.0f * AI_DECEL * gap) * 0.9f;
}

void recycleCar(AICar &c)
{
    float px = player.x;
    float pz = player.z;

    bool alongX = (c.dir == EAST || c.dir == WEST);

    float &along    = alongX ? c.x : c.z;
    float &across   = alongX ? c.z : c.x;
    float playerAlong  = alongX ? px : pz;
    float playerAcross = alongX ? pz : px;

    float lat = across - playerAcross;

    if (fabs(lat) > AI_WRAP)
    {
        across -= ROAD_PERIOD * floorf(lat / ROAD_PERIOD + 0.5f);

        if (fabs(along - playerAlong) < 45.0f)
            along = playerAlong + ((along >= playerAlong) ? 50.0f : -50.0f);
    }

    if (along > playerAlong + AI_WRAP)
        along -= 2.0f * AI_WRAP;
    else if (along < playerAlong - AI_WRAP)
        along += 2.0f * AI_WRAP;
}

void updateTraffic(float dt)
{
    for (size_t i = 0; i < traffic.size(); i++)
    {
        AICar &c = traffic[i];

        float fx = DIR_X[c.dir];
        float fz = DIR_Z[c.dir];

        float pos    = c.x * fx + c.z * fz;
        float target = c.maxSpeed;

        // ---------- Traffic signals ----------
        int state = stateForDir(c.dir);

        if (state != 2)
        {
            float centre = ROAD1 + ROAD_PERIOD *
                           ceilf((pos + STOP_CENTER_DIST - 0.6f - ROAD1) / ROAD_PERIOD);

            float d       = centre - pos;
            float stopGap = d - STOP_CENTER_DIST;

            if (d > 0.0f && stopGap > -0.6f && stopGap < 14.0f)
            {
                float brakeDist = c.speed * c.speed / (2.0f * AI_BRAKE);

                bool goThrough = (state == 1 && stopGap < brakeDist);

                if (!goThrough)
                {
                    float allowed = (stopGap <= 0.2f)
                                    ? 0.0f
                                    : sqrt(2.0f * AI_DECEL * stopGap);

                    target = min(target, allowed);
                }
            }
        }

        // ---------- Cars ahead ----------
        for (size_t j = 0; j < traffic.size(); j++)
        {
            if (j == i)
                continue;

            target = min(target, obstacleLimit(c, traffic[j].x, traffic[j].z));
        }

        target = min(target, obstacleLimit(c, player.x, player.z));

        // ---------- Stopped after a collision ----------
        if (c.stopTimer > 0.0f)
        {
            c.stopTimer -= dt;
            target = 0.0f;
        }

        // ---------- Speed control ----------
        if (c.speed < target)
            c.speed = min(target, c.speed + AI_ACCEL * dt);
        else if (c.speed > target)
            c.speed = max(target, c.speed - AI_BRAKE * dt);

        c.braking = (target < 0.5f) || (c.speed > target + 0.3f);

        // ---------- Move ----------
        c.x += fx * c.speed * dt;
        c.z += fz * c.speed * dt;

        recycleCar(c);
    }
}

// ---- SIMULATION UPDATE ----

void updateSignals(float dt)
{
    signalTimer += dt;

    if (signalTimer >= PHASE_TIME[signalPhase])
    {
        signalTimer -= PHASE_TIME[signalPhase];
        signalPhase  = (signalPhase + 1) % 6;
    }
}

void updateCamera(float dt)
{
    float diff = wrap180(player.heading - camHeading);

    camHeading += diff * min(1.0f, 6.0f * dt);
}

void updateSimulation(float dt)
{
    simTime += dt;

    updateSignals(dt);
    updatePlayer(dt);
    updateTraffic(dt);
    updateParticles(dt);

    if (messageTimer > 0.0f)
        messageTimer -= dt;
}

// Screen effects use real time (so they still fade in slow motion / pause)
void updateEffects(float realDt)
{
    if (flashTimer > 0.0f) flashTimer -= realDt;
    if (shakeTimer > 0.0f) shakeTimer -= realDt;
    if (slowTimer  > 0.0f) slowTimer  -= realDt;
    if (cardTimer  > 0.0f) cardTimer  -= realDt;

    if (redFlash > 0.0f)
    {
        redFlash -= realDt * 1.4f;
        if (redFlash < 0.0f)
            redFlash = 0.0f;
    }
}

// ---- CAMERA ----

void setupCamera()
{
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // Screen shake: a small random offset applied in eye space
    if (shakeTimer > 0.0f)
    {
        float m = shakeMag * (shakeTimer / SHAKE_TIME);
        glTranslatef(frand(-m, m), frand(-m, m), 0.0f);
    }

    if (camMode == 0)
    {
        float h  = deg2rad(camHeading);
        float fx = sin(h);
        float fz = cos(h);

        float dist   = (9.0f + fabs(player.speed) * 0.15f) * camZoom;
        float height = 4.5f * camZoom;

        gluLookAt(player.x - fx * dist, height, player.z - fz * dist,
                  player.x + fx * 4.0f, 1.0,    player.z + fz * 4.0f,
                  0.0, 1.0, 0.0);
    }
    else if (camMode == 1)
    {
        gluLookAt(player.x + 30.0 * camZoom, 30.0 * camZoom, player.z + 30.0 * camZoom,
                  player.x, 0.0, player.z,
                  0.0, 1.0, 0.0);
    }
    else if (camMode == 2)
    {
        gluLookAt(player.x, 60.0 * camZoom, player.z,
                  player.x, 0.0, player.z,
                  0.0, 0.0, -1.0);
    }
    else
    {
        float h  = deg2rad(player.heading);
        float fx = sin(h);
        float fz = cos(h);

        float ex = player.x + fx * 0.3f;
        float ez = player.z + fz * 0.3f;

        gluLookAt(ex, 0.95, ez,
                  ex + fx * 10.0f, 0.9, ez + fz * 10.0f,
                  0.0, 1.0, 0.0);
    }
}

// ---- HUD ----

void drawText(float x, float y, const string &text, void *font)
{
    glRasterPos2f(x, y);

    for (size_t i = 0; i < text.length(); i++)
        glutBitmapCharacter(font, text[i]);
}

void drawRect(float x1, float y1, float x2, float y2)
{
    glBegin(GL_QUADS);
    glVertex2f(x1, y1);
    glVertex2f(x2, y1);
    glVertex2f(x2, y2);
    glVertex2f(x1, y2);
    glEnd();
}

void drawDisc(float cx, float cy, float rad, float r, float g, float b)
{
    glColor3f(r, g, b);

    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);

    for (int i = 0; i <= 24; i++)
    {
        float a = i * 2.0f * PI / 24.0f;
        glVertex2f(cx + cos(a) * rad, cy + sin(a) * rad);
    }

    glEnd();
}

// Red glow along the four screen edges (collision feedback)
void drawRedEdges(float a)
{
    float bw = winW * 0.14f;
    float bh = winH * 0.18f;

    glBegin(GL_QUADS);

    // left
    glColor4f(1, 0, 0, a); glVertex2f(0, 0);
    glColor4f(1, 0, 0, 0); glVertex2f(bw, 0);
    glColor4f(1, 0, 0, 0); glVertex2f(bw, winH);
    glColor4f(1, 0, 0, a); glVertex2f(0, winH);

    // right
    glColor4f(1, 0, 0, a); glVertex2f(winW, 0);
    glColor4f(1, 0, 0, 0); glVertex2f(winW - bw, 0);
    glColor4f(1, 0, 0, 0); glVertex2f(winW - bw, winH);
    glColor4f(1, 0, 0, a); glVertex2f(winW, winH);

    // bottom
    glColor4f(1, 0, 0, a); glVertex2f(0, 0);
    glColor4f(1, 0, 0, a); glVertex2f(winW, 0);
    glColor4f(1, 0, 0, 0); glVertex2f(winW, bh);
    glColor4f(1, 0, 0, 0); glVertex2f(0, bh);

    // top
    glColor4f(1, 0, 0, a); glVertex2f(0, winH);
    glColor4f(1, 0, 0, a); glVertex2f(winW, winH);
    glColor4f(1, 0, 0, 0); glVertex2f(winW, winH - bh);
    glColor4f(1, 0, 0, 0); glVertex2f(0, winH - bh);

    glEnd();
}

// Challan card shown after an offence
void drawChallanCard()
{
    if (cardTimer <= 0.0f)
        return;

    float alpha = clampf(cardTimer, 0.0f, 1.0f);

    float cw = 360.0f;
    float ch = 120.0f;
    float x1 = winW * 0.5f - cw * 0.5f;
    float y2 = winH * 0.5f + 70.0f;
    float y1 = y2 - ch;

    char buf[160];
    char tbuf[16];

    // card body
    glColor4f(0.97f, 0.97f, 0.92f, 0.95f * alpha);
    drawRect(x1, y1, x1 + cw, y2);

    // header strip
    glColor4f(0.75f, 0.05f, 0.05f, alpha);
    drawRect(x1, y2 - 28, x1 + cw, y2);

    glColor4f(1.0f, 1.0f, 1.0f, alpha);
    snprintf(buf, sizeof(buf), "TRAFFIC CHALLAN   No. CH-%04d", lastChallan.number);
    drawText(x1 + 12, y2 - 20, buf, GLUT_BITMAP_HELVETICA_12);

    glColor4f(0.1f, 0.1f, 0.1f, alpha);

    snprintf(buf, sizeof(buf), "Offence: %s", lastChallan.offence.c_str());
    drawText(x1 + 12, y2 - 48, buf, GLUT_BITMAP_HELVETICA_12);

    formatTime(lastChallan.time, tbuf, sizeof(tbuf));
    snprintf(buf, sizeof(buf), "Time: %s", tbuf);
    drawText(x1 + 12, y2 - 68, buf, GLUT_BITMAP_HELVETICA_12);

    glColor4f(0.7f, 0.0f, 0.0f, alpha);
    snprintf(buf, sizeof(buf), "Fine: Rs. %d", lastChallan.fine);
    drawText(x1 + 12, y2 - 90, buf, GLUT_BITMAP_HELVETICA_18);

    snprintf(buf, sizeof(buf), "Licence points: -%d", lastChallan.points);
    drawText(x1 + 200, y2 - 90, buf, GLUT_BITMAP_HELVETICA_12);

    glColor4f(0.1f, 0.1f, 0.1f, alpha);
    snprintf(buf, sizeof(buf), "Points left: %d / %d", licencePoints, MAX_LICENCE_POINTS);
    drawText(x1 + 200, y2 - 108, buf, GLUT_BITMAP_HELVETICA_12);
}

void drawOverlay()
{
    glDisable(GL_FOG);
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, winW, 0, winH);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    char buf[160];
    char tbuf[16];

    // ---- Screen effects first (under the HUD) ----
    if (redFlash > 0.0f)
    {
        glColor4f(1.0f, 0.0f, 0.0f, redFlash * 0.15f);
        drawRect(0, 0, winW, winH);
        drawRedEdges(redFlash);
    }

    if (flashTimer > 0.0f)
    {
        glColor4f(1.0f, 1.0f, 1.0f, clampf(flashTimer / FLASH_TIME, 0.0f, 1.0f));
        drawRect(0, 0, winW, winH);
    }

    // ---- Info panel ----
    glColor4f(0.0f, 0.0f, 0.0f, 0.55f);
    drawRect(10, winH - 175, 370, winH - 10);

    glColor3f(1.0f, 1.0f, 1.0f);
    drawText(20, winH - 32, "3D TRAFFIC SIMULATOR", GLUT_BITMAP_HELVETICA_18);

    float kmh = fabs(player.speed) * 3.6f;
    const char *gear = (player.speed > 0.3f) ? "D" : ((player.speed < -0.3f) ? "R" : "N");

    snprintf(buf, sizeof(buf), "Speed: %d km/h     Gear: %s", (int)kmh, gear);
    drawText(20, winH - 58, buf, GLUT_BITMAP_HELVETICA_18);

    snprintf(buf, sizeof(buf), "Camera: %s%s", camNames[camMode],
             isOnRoad(player.x, player.z) ? "" : "     (OFF ROAD)");
    drawText(20, winH - 80, buf, GLUT_BITMAP_HELVETICA_12);

    snprintf(buf, sizeof(buf), "Red-light violations: %d     Collisions: %d",
             violations, collisions);
    drawText(20, winH - 102, buf, GLUT_BITMAP_HELVETICA_12);

    glColor3f(0.75f, 0.85f, 1.0f);
    drawText(20, winH - 128, "DDA - Lane Centre Lines and Stop Lines", GLUT_BITMAP_HELVETICA_12);
    drawText(20, winH - 146, "Bresenham - Road Edges and Shape Outline", GLUT_BITMAP_HELVETICA_12);
    drawText(20, winH - 164, "Flood Fill - Car Silhouette (west of start)", GLUT_BITMAP_HELVETICA_12);

    // ---- Licence / fines / damage panel ----
    glColor4f(0.0f, 0.0f, 0.0f, 0.55f);
    drawRect(10, winH - 272, 370, winH - 182);

    // licence points
    glColor3f(1.0f, 1.0f, 1.0f);
    snprintf(buf, sizeof(buf), "Licence points: %d / %d", licencePoints, MAX_LICENCE_POINTS);
    drawText(20, winH - 202, buf, GLUT_BITMAP_HELVETICA_12);

    float lr = licencePoints / (float)MAX_LICENCE_POINTS;

    glColor4f(0.2f, 0.2f, 0.2f, 0.9f);
    drawRect(210, winH - 206, 360, winH - 192);
    glColor3f(1.0f - lr, lr, 0.15f);
    drawRect(210, winH - 206, 210 + 150 * lr, winH - 192);

    // fines
    glColor3f(1.0f, 0.85f, 0.4f);
    snprintf(buf, sizeof(buf), "Total fines: Rs. %d     Challans: %d", totalFines, challanCount);
    drawText(20, winH - 224, buf, GLUT_BITMAP_HELVETICA_12);

    // damage
    glColor3f(1.0f, 1.0f, 1.0f);
    drawText(20, winH - 248, "Car damage:", GLUT_BITMAP_HELVETICA_12);

    float dr = clampf(damage / MAX_DAMAGE, 0.0f, 1.0f);

    glColor4f(0.2f, 0.2f, 0.2f, 0.9f);
    drawRect(110, winH - 252, 300, winH - 238);
    glColor3f(dr, 1.0f - dr * 0.85f, 0.1f);
    drawRect(110, winH - 252, 110 + 190 * dr, winH - 238);

    snprintf(buf, sizeof(buf), "%d%%", (int)damage);
    glColor3f(1.0f, 1.0f, 1.0f);
    drawText(310, winH - 248, buf, GLUT_BITMAP_HELVETICA_12);

    if (damage > SMOKE_DAMAGE)
    {
        glColor3f(1.0f, 0.4f, 0.2f);
        drawText(20, winH - 266, "WARNING: engine smoking!", GLUT_BITMAP_HELVETICA_12);
    }

    // ---- Violation log ----
    if (!challanLog.empty())
    {
        float rowH   = 18.0f;
        float top    = winH - 280.0f;
        float height = 30.0f + rowH * challanLog.size();

        glColor4f(0.0f, 0.0f, 0.0f, 0.55f);
        drawRect(10, top - height, 370, top);

        glColor3f(1.0f, 0.6f, 0.6f);
        drawText(20, top - 20, "CHALLAN LOG (latest offences)", GLUT_BITMAP_HELVETICA_12);

        glColor3f(1.0f, 1.0f, 1.0f);

        for (size_t i = 0; i < challanLog.size(); i++)
        {
            const Challan &c = challanLog[challanLog.size() - 1 - i];

            formatTime(c.time, tbuf, sizeof(tbuf));
            snprintf(buf, sizeof(buf), "#%d  %s  %s  Rs.%d  -%dpt",
                     c.number, tbuf, c.offence.c_str(), c.fine, c.points);

            drawText(20, top - 20 - rowH * (i + 1), buf, GLUT_BITMAP_HELVETICA_12);
        }
    }

    // ---- Signal indicator for the direction the player faces ----
    int ns, ew;
    getSignalStates(ns, ew);

    float h = deg2rad(player.heading);
    int myState = (fabs(sin(h)) > fabs(cos(h))) ? ew : ns;

    float bx = winW - 70.0f;
    float by = winH - 150.0f;

    glColor4f(0.0f, 0.0f, 0.0f, 0.65f);
    drawRect(bx, by, bx + 56, by + 130);

    drawDisc(bx + 28, by + 108, 14, myState == 0 ? 1.0f : 0.25f, 0.0f, 0.0f);
    drawDisc(bx + 28, by +  65, 14, myState == 1 ? 1.0f : 0.25f, myState == 1 ? 0.8f : 0.18f, 0.0f);
    drawDisc(bx + 28, by +  22, 14, 0.0f, myState == 2 ? 1.0f : 0.20f, myState == 2 ? 0.15f : 0.02f);

    glColor3f(1.0f, 1.0f, 1.0f);
    snprintf(buf, sizeof(buf), "%ds", (int)ceil(PHASE_TIME[signalPhase] - signalTimer));
    drawText(bx + 14, by - 18, buf, GLUT_BITMAP_HELVETICA_12);

    // ---- Speedometer bar ----
    float ratio = clampf(fabs(player.speed) / MAX_SPEED, 0.0f, 1.0f);

    float sx = winW - 260.0f;
    float sy = 55.0f;

    glColor4f(0.0f, 0.0f, 0.0f, 0.6f);
    drawRect(sx - 6, sy - 6, sx + 236, sy + 26);

    glColor3f(ratio, 1.0f - ratio * 0.8f, 0.1f);
    drawRect(sx, sy, sx + 230 * ratio, sy + 20);

    glColor3f(1.0f, 1.0f, 1.0f);
    drawText(sx, sy + 32, "SPEED", GLUT_BITMAP_HELVETICA_12);

    // ---- Centre message ----
    if (messageTimer > 0.0f)
    {
        float alpha = clampf(messageTimer, 0.0f, 1.0f);

        glColor4f(messageR, messageG, messageB, alpha);
        drawText(winW * 0.5f - 110.0f, winH - 120.0f, messageText, GLUT_BITMAP_HELVETICA_18);
    }

    // ---- Challan card ----
    drawChallanCard();

    if (paused)
    {
        glColor3f(1.0f, 1.0f, 0.3f);
        drawText(winW * 0.5f - 40.0f, winH * 0.5f, "PAUSED", GLUT_BITMAP_HELVETICA_18);
    }

    // ---- Licence suspended screen ----
    if (suspended)
    {
        glColor4f(0.0f, 0.0f, 0.0f, 0.65f);
        drawRect(0, 0, winW, winH);

        glColor4f(0.8f, 0.05f, 0.05f, 0.95f);
        drawRect(winW * 0.5f - 230, winH * 0.5f - 60, winW * 0.5f + 230, winH * 0.5f + 70);

        glColor3f(1.0f, 1.0f, 1.0f);
        drawText(winW * 0.5f - 110, winH * 0.5f + 35, "LICENCE SUSPENDED", GLUT_BITMAP_TIMES_ROMAN_24);

        snprintf(buf, sizeof(buf), "Total fines: Rs. %d   Challans: %d", totalFines, challanCount);
        drawText(winW * 0.5f - 130, winH * 0.5f, buf, GLUT_BITMAP_HELVETICA_18);

        drawText(winW * 0.5f - 85, winH * 0.5f - 35, "Press R to restart", GLUT_BITMAP_HELVETICA_18);
    }

    // ---- Controls ----
    glColor4f(0.0f, 0.0f, 0.0f, 0.55f);
    drawRect(10, 8, 780, 52);

    glColor3f(1.0f, 1.0f, 1.0f);
    drawText(20, 34, "W/S or Up/Down: Gas / Brake-Reverse     A/D or Left/Right: Steer     SPACE: Handbrake",
             GLUT_BITMAP_HELVETICA_12);
    drawText(20, 16, "C: Camera     +/- or Wheel: Zoom     P: Pause     R: Reset     ESC: Exit",
             GLUT_BITMAP_HELVETICA_12);

    glMatrixMode(GL_PROJECTION);
    glPopMatrix();

    glMatrixMode(GL_MODELVIEW);
    glPopMatrix();

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
}

// ---- DISPLAY ----

bool tooFar(float x, float z, float limit)
{
    float dx = x - player.x;
    float dz = z - player.z;

    return dx * dx + dz * dz > limit * limit;
}

void display()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_LIGHTING);

    bool nearCam = (camMode == 0 || camMode == 3);

    if (nearCam)
        glEnable(GL_FOG);
    else
        glDisable(GL_FOG);

    float cull = nearCam ? 78.0f : 130.0f;

    setupCamera();

    GLfloat lightPos[] = { 0.5f, 1.0f, 0.4f, 0.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

    drawRoads();

    int ii0 = nearestRoadIndex(player.x);
    int jj0 = nearestRoadIndex(player.z);

    for (int i = ii0 - DRAW_RANGE; i <= ii0 + DRAW_RANGE; i++)
    {
        for (int j = jj0 - DRAW_RANGE; j <= jj0 + DRAW_RANGE; j++)
        {
            float cx = ROAD1 + i * ROAD_PERIOD;
            float cz = ROAD1 + j * ROAD_PERIOD;

            if (tooFar(cx, cz, cull + ROAD_PERIOD * 0.5f))
                continue;

            glPushMatrix();
            glTranslatef(cx, 0.0f, cz);
            glCallList(tileList);
            glPopMatrix();
        }
    }

    glCallList(billboardList);

    int bi0 = (int)floorf(player.x / ROAD_PERIOD + 0.5f);
    int bj0 = (int)floorf(player.z / ROAD_PERIOD + 0.5f);

    for (int bi = bi0 - DRAW_RANGE; bi <= bi0 + DRAW_RANGE; bi++)
    {
        for (int bj = bj0 - DRAW_RANGE; bj <= bj0 + DRAW_RANGE; bj++)
        {
            float cx = bi * ROAD_PERIOD;
            float cz = bj * ROAD_PERIOD;

            if (tooFar(cx, cz, cull + 20.0f))
                continue;

            drawBlock(bi, bj, !tooFar(cx, cz, 60.0f));
        }
    }

    for (int i = ii0 - DRAW_RANGE; i <= ii0 + DRAW_RANGE; i++)
    {
        for (int j = jj0 - DRAW_RANGE; j <= jj0 + DRAW_RANGE; j++)
        {
            float cx = ROAD1 + i * ROAD_PERIOD;
            float cz = ROAD1 + j * ROAD_PERIOD;

            if (tooFar(cx, cz, cull))
                continue;

            drawIntersection(cx, cz);
        }
    }

    // ---- cars ----
    for (size_t i = 0; i < traffic.size(); i++)
    {
        const AICar &c = traffic[i];

        drawCar(c.x, c.z, DIR_HEADING[c.dir],
                c.r, c.g, c.b, c.braking, false, 0.0f,
                c.stopTimer > 0.0f);          // hit cars flash their hazards
    }

    if (camMode != 3)
    {
        // the player's car gets darker / duller as damage builds up
        float t = clampf(damage / MAX_DAMAGE, 0.0f, 1.0f);

        drawCar(player.x, player.z, player.heading,
                0.10f + 0.20f * t, 0.30f - 0.10f * t, 1.00f - 0.65f * t,
                player.braking, player.reversing, player.steer * 28.0f,
                hazardTimer > 0.0f);
    }

    // ---- sparks and smoke ----
    drawParticles();

    drawOverlay();

    glutSwapBuffers();
}

// ---- INPUT ----

void keyboard(unsigned char key, int x, int y)
{
    (void)x; (void)y;

    if (key == 27)
        exit(0);

    key = (unsigned char)tolower(key);

    keyDown[key] = true;

    if (key == 'r')
    {
        fullReset();
        spawnTraffic();
    }

    if (key == 'c')
        camMode = (camMode + 1) % 4;

    if (key == 'p')
        paused = !paused;

    if (key == '+' || key == '=')
        camZoom = clampf(camZoom * 0.9f, 0.5f, 2.2f);

    if (key == '-' || key == '_')
        camZoom = clampf(camZoom * 1.1f, 0.5f, 2.2f);
}

void keyboardUp(unsigned char key, int x, int y)
{
    (void)x; (void)y;

    key = (unsigned char)tolower(key);

    keyDown[key] = false;
}

void specialKeyboard(int key, int x, int y)
{
    (void)x; (void)y;

    if (key >= 0 && key < 256)
        specialDown[key] = true;
}

void specialKeyboardUp(int key, int x, int y)
{
    (void)x; (void)y;

    if (key >= 0 && key < 256)
        specialDown[key] = false;
}

void mouseWheel(int wheel, int direction, int x, int y)
{
    (void)wheel; (void)x; (void)y;

    if (direction > 0)
        camZoom = clampf(camZoom * 0.92f, 0.5f, 2.2f);
    else
        camZoom = clampf(camZoom * 1.08f, 0.5f, 2.2f);
}

// ---- TIMER  (about 60 frames per second, frame-rate independent physics) ----

void timer(int value)
{
    (void)value;

    int   now = glutGet(GLUT_ELAPSED_TIME);
    float dt  = (now - lastTime) / 1000.0f;

    lastTime = now;

    if (dt > 0.05f)
        dt = 0.05f;

    float realDt = dt;

    updateEffects(realDt);

    // slow motion on a hard hit
    if (slowTimer > 0.0f)
        dt *= 0.3f;

    if (!paused)
        updateSimulation(dt);

    updateCamera(dt);

    glutPostRedisplay();

    glutTimerFunc(16, timer, 0);
}

// ---- RESHAPE ----

void reshape(int width, int height)
{
    if (height == 0)
        height = 1;

    winW = width;
    winH = height;

    glViewport(0, 0, width, height);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();

    gluPerspective(45.0, (double)width / (double)height, 0.3, 300.0);

    glMatrixMode(GL_MODELVIEW);
}

// ---- OPENGL INITIALISATION ----

void initOpenGL()
{
    glClearColor(0.55f, 0.75f, 0.95f, 1.0f);

    glEnable(GL_DEPTH_TEST);
    glShadeModel(GL_SMOOTH);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

    GLfloat ambient[]  = { 0.38f, 0.38f, 0.42f, 1.0f };
    GLfloat diffuse[]  = { 0.85f, 0.85f, 0.80f, 1.0f };

    glLightfv(GL_LIGHT0, GL_AMBIENT, ambient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse);

    GLfloat fogColor[] = { 0.55f, 0.75f, 0.95f, 1.0f };

    glFogi(GL_FOG_MODE, GL_LINEAR);
    glFogfv(GL_FOG_COLOR, fogColor);
    glFogf(GL_FOG_START, 25.0f);
    glFogf(GL_FOG_END,   72.0f);
    glHint(GL_FOG_HINT, GL_NICEST);

    buildTileList();
    buildBillboardList();
}

// ---- MAIN ----

int main(int argc, char **argv)
{
    for (int i = 0; i < 256; i++)
    {
        keyDown[i]     = false;
        specialDown[i] = false;
    }

    glutInit(&argc, argv);

    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(WINDOW_WIDTH, WINDOW_HEIGHT);
    glutCreateWindow("3D Traffic Simulator");

    initOpenGL();

    resetPlayer();
    spawnTraffic();

    glutIgnoreKeyRepeat(1);

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyboard);
    glutKeyboardUpFunc(keyboardUp);
    glutSpecialFunc(specialKeyboard);
    glutSpecialUpFunc(specialKeyboardUp);
    glutMouseWheelFunc(mouseWheel);

    lastTime = glutGet(GLUT_ELAPSED_TIME);
    glutTimerFunc(16, timer, 0);

    glutMainLoop();

    return 0;
}