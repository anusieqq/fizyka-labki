#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <PxPhysicsAPI.h>
#include <algorithm>
#include <vector>

using namespace physx;

constexpr float kAngle = 25.0f * 3.14159265f / 180.0f;  // nachylenie płaszczyzn
constexpr float kStep = 1.0f / 60.0f;                  // krok symulacji


struct Body { PxRigidActor* actor; PxVec3 half; float color[3]; };

static PxDefaultAllocator     gAllocator;
static PxDefaultErrorCallback gErrorCallback;
static PxFoundation* gFoundation;
static PxPhysics* gPhysics;
static PxScene* gScene;
static std::vector<Body>      gBodies;
static PxMaterial* gCubeMat;     // materiał kostek
static PxTransform            gSpawnPose;   // pozycja startowa kostki na płaszczyźnie 1

static PxRigidActor* addBox(const PxTransform& pose, PxVec3 half, PxMaterial* mat,
    bool dynamic, float r, float g, float b)
{
    PxRigidActor* actor;
    if (dynamic) {
        PxRigidDynamic* d = gPhysics->createRigidDynamic(pose);
        PxRigidActorExt::createExclusiveShape(*d, PxBoxGeometry(half), *mat);
        PxRigidBodyExt::updateMassAndInertia(*d, 1.0f);
        actor = d;
    }
    else {
        PxRigidStatic* s = gPhysics->createRigidStatic(pose);
        PxRigidActorExt::createExclusiveShape(*s, PxBoxGeometry(half), *mat);
        actor = s;
    }
    gScene->addActor(*actor);
    gBodies.push_back({ actor, half, { r, g, b } });
    return actor;
}

static void spawnCube()
{
    addBox(gSpawnPose, PxVec3(0.5f), gCubeMat, true, 0.90f, 0.35f, 0.30f);
}

static void resetCubes()   // usuwa wszystkie kostki i tworzy jedną na starcie
{
    auto isCube = [](const Body& b) { return b.actor->is<PxRigidDynamic>() != nullptr; };
    for (const Body& b : gBodies)
        if (isCube(b)) b.actor->release();   // release() usuwa też aktora ze sceny
    gBodies.erase(std::remove_if(gBodies.begin(), gBodies.end(), isCube), gBodies.end());
    spawnCube();
}

static void initPhysics()
{
    gFoundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);
    gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, PxTolerancesScale());

    PxSceneDesc desc(gPhysics->getTolerancesScale());
    desc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
    desc.cpuDispatcher = PxDefaultCpuDispatcherCreate(2);
    desc.filterShader = PxDefaultSimulationFilterShader;
    gScene = gPhysics->createScene(desc);

    // materiały: (tarcie statyczne, tarcie dynamiczne, sprężystość)
    PxMaterial* rampMat = gPhysics->createMaterial(0.30f, 0.30f, 0.10f);
    PxMaterial* floorMat = gPhysics->createMaterial(0.60f, 0.50f, 0.05f);
    gCubeMat = gPhysics->createMaterial(0.30f, 0.30f, 0.10f);

    // kwaterniony: obrót wokół osi Z o kąt nachylenia
    PxQuat tiltRight(-kAngle, PxVec3(0, 0, 1));   // opada w stronę +X
    PxQuat tiltLeft(kAngle, PxVec3(0, 0, 1));   // opada w stronę -X

    // scena: płaszczyzna 1 -> płaszczyzna 2 -> płaska platforma
    PxTransform ramp1(PxVec3(-2.0f, 6.0f, 0.0f), tiltRight);
    addBox(ramp1, PxVec3(4.0f, 0.2f, 2.0f), rampMat, false, 0.55f, 0.65f, 0.80f);
    addBox(PxTransform(PxVec3(1.0f, 1.5f, 0.0f), tiltLeft), PxVec3(4.0f, 0.2f, 2.0f), rampMat, false, 0.60f, 0.80f, 0.60f);
    addBox(PxTransform(PxVec3(-8.0f, -1.5f, 0.0f)), PxVec3(6.0f, 0.2f, 2.0f), floorMat, false, 0.85f, 0.75f, 0.55f);

    // kostka startuje na górze płaszczyzny 1, z tą samą orientacją co ona
    gSpawnPose = PxTransform(ramp1.transform(PxVec3(-3.0f, 0.7f, 0.0f)), tiltRight);
    spawnCube();
}

// rendering
static void drawCube()   // sześcian o boku 2, skalowany do half-extents
{
    glBegin(GL_QUADS);
    for (int face = 0; face < 6; ++face) {
        int axis = face / 2, u = (axis + 1) % 3, v = (axis + 2) % 3;
        float s = (face % 2) ? -1.0f : 1.0f;
        float n[3] = { 0, 0, 0 }; n[axis] = s;
        glNormal3fv(n);
        const float uv[4][2] = { { -1, -1 }, { 1, -1 }, { 1, 1 }, { -1, 1 } };
        for (auto& q : uv) {
            float p[3]; p[axis] = s; p[u] = q[0]; p[v] = q[1];
            glVertex3fv(p);
        }
    }
    glEnd();
}

static void setupCamera(int w, int h)
{
    glViewport(0, 0, w, h);
    float aspect = float(w) / float(h), nearZ = 0.1f, top = nearZ * 0.4142f;  // fov ~45°
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glFrustum(-top * aspect, top * aspect, -top, top, nearZ, 100.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(0.0f, 0.0f, -24.0f);
    glRotatef(20.0f, 0.0f, 1.0f, 0.0f);
    glTranslatef(4.5f, -2.0f, 0.0f);
}

static void render(GLFWwindow* window)
{
    int w, h;
    glfwGetFramebufferSize(window, &w, &h);
    glClearColor(0.12f, 0.13f, 0.16f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    setupCamera(w, h);

    const GLfloat lightPos[4] = { 5.0f, 15.0f, 10.0f, 1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

    for (const Body& b : gBodies) {
        glPushMatrix();
        PxMat44 m(b.actor->getGlobalPose());
        glMultMatrixf(m.front());
        glScalef(b.half.x, b.half.y, b.half.z);
        glColor3fv(b.color);
        drawCube();
        glPopMatrix();
    }
}


static void onKey(GLFWwindow* window, int key, int, int action, int)
{
    if (action != GLFW_PRESS) return;
    if (key == GLFW_KEY_SPACE)  spawnCube();
    if (key == GLFW_KEY_R)      resetCubes();
    if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, GLFW_TRUE);
}


int main()
{
    glfwInit();
    GLFWwindow* window = glfwCreateWindow(1280, 720, "Ruch po pochylej powierzchni", nullptr, nullptr);
    glfwMakeContextCurrent(window);
    glfwSetKeyCallback(window, onKey);
    gladLoadGL(glfwGetProcAddress);
    glfwSwapInterval(1);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);

    initPhysics();

    while (!glfwWindowShouldClose(window)) {
        gScene->simulate(kStep);
        gScene->fetchResults(true);
        render(window);
        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    gScene->release();
    gPhysics->release();
    gFoundation->release();
    glfwTerminate();
}