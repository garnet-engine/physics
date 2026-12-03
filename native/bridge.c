#include <box2d/box2d.h>
#include <stdint.h>

uint32_t gp_world(float gravity_x, float gravity_y) {
    b2WorldDef definition = b2DefaultWorldDef();
    definition.gravity = (b2Vec2){gravity_x, gravity_y};
    return b2StoreWorldId(b2CreateWorld(&definition));
}
/* A world whose parallel work goes through a caller-provided task system.
   workers is b2WorldDef.workerCount; Box2D clamps it to B2_MAX_WORKERS (64). */
uint32_t gp_world_tasks(float gravity_x, float gravity_y, int32_t workers, b2EnqueueTaskCallback* enqueue,
                        b2FinishTaskCallback* finish, void* context) {
    b2WorldDef definition = b2DefaultWorldDef();
    definition.gravity = (b2Vec2){gravity_x, gravity_y};
    definition.workerCount = workers;
    definition.enqueueTask = enqueue;
    definition.finishTask = finish;
    definition.userTaskContext = context;
    return b2StoreWorldId(b2CreateWorld(&definition));
}
void gp_close(uint32_t world) {
    b2DestroyWorld(b2LoadWorldId(world));
}
uint64_t gp_body(uint32_t world, int32_t kind, float x, float y, float angle) {
    b2BodyDef definition = b2DefaultBodyDef();
    definition.type = (b2BodyType)kind;
    definition.position = (b2Vec2){x, y};
    definition.rotation = b2MakeRot(angle);
    return b2StoreBodyId(b2CreateBody(b2LoadWorldId(world), &definition));
}
static b2ShapeDef gp_shape_def(float density, float friction, float restitution, uint64_t category, uint64_t mask, bool sensor) {
    b2ShapeDef definition = b2DefaultShapeDef();
    definition.enableContactEvents = true;
    definition.enableSensorEvents = true;
    definition.isSensor = sensor;
    definition.filter.categoryBits = category;
    definition.filter.maskBits = mask;
    definition.density = density;
    definition.material.friction = friction;
    definition.material.restitution = restitution;
    return definition;
}
uint64_t gp_box(uint64_t body, float width, float height, float density, float friction, float restitution,
                uint64_t category, uint64_t mask, bool sensor, float offset_x, float offset_y, float angle) {
    b2ShapeDef definition = gp_shape_def(density, friction, restitution, category, mask, sensor);
    b2Polygon polygon = b2MakeOffsetBox(width * 0.5f, height * 0.5f, (b2Vec2){offset_x, offset_y}, b2MakeRot(angle));
    return b2StoreShapeId(b2CreatePolygonShape(b2LoadBodyId(body), &definition, &polygon));
}
uint64_t gp_circle(uint64_t body, float x, float y, float radius, float density, float friction, float restitution,
                   uint64_t category, uint64_t mask, bool sensor) {
    b2ShapeDef definition = gp_shape_def(density, friction, restitution, category, mask, sensor);
    b2Circle circle = {(b2Vec2){x, y}, radius};
    return b2StoreShapeId(b2CreateCircleShape(b2LoadBodyId(body), &definition, &circle));
}
uint64_t gp_capsule(uint64_t body, float x1, float y1, float x2, float y2, float radius, float density, float friction,
                    float restitution, uint64_t category, uint64_t mask, bool sensor) {
    b2ShapeDef definition = gp_shape_def(density, friction, restitution, category, mask, sensor);
    b2Capsule capsule = {(b2Vec2){x1, y1}, (b2Vec2){x2, y2}, radius};
    return b2StoreShapeId(b2CreateCapsuleShape(b2LoadBodyId(body), &definition, &capsule));
}
/* Points are body-local. Returns 0 when the points do not form a valid convex hull. */
uint64_t gp_polygon(uint64_t body, const float* points, int32_t count, float radius, float density, float friction,
                    float restitution, uint64_t category, uint64_t mask, bool sensor) {
    if (count < 3 || count > B2_MAX_POLYGON_VERTICES) return 0;
    b2Vec2 vertices[B2_MAX_POLYGON_VERTICES];
    for (int32_t i = 0; i < count; ++i) vertices[i] = (b2Vec2){points[i * 2], points[i * 2 + 1]};
    b2Hull hull = b2ComputeHull(vertices, count);
    if (hull.count == 0) return 0;
    b2ShapeDef definition = gp_shape_def(density, friction, restitution, category, mask, sensor);
    b2Polygon polygon = b2MakePolygon(&hull, radius);
    return b2StoreShapeId(b2CreatePolygonShape(b2LoadBodyId(body), &definition, &polygon));
}
uint64_t gp_distance_joint(uint32_t world, uint64_t a, uint64_t b, float ax, float ay, float bx, float by, float length) {
    b2DistanceJointDef definition = b2DefaultDistanceJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.localAnchorA = (b2Vec2){ax, ay};
    definition.localAnchorB = (b2Vec2){bx, by};
    definition.length = length;
    return b2StoreJointId(b2CreateDistanceJoint(b2LoadWorldId(world), &definition));
}
uint64_t gp_revolute_joint(uint32_t world, uint64_t a, uint64_t b, float ax, float ay, float bx, float by,
                           bool enable_limit, float lower_angle, float upper_angle,
                           bool enable_motor, float max_motor_torque, float motor_speed, bool collide_connected) {
    b2RevoluteJointDef definition = b2DefaultRevoluteJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.localAnchorA = (b2Vec2){ax, ay};
    definition.localAnchorB = (b2Vec2){bx, by};
    definition.enableLimit = enable_limit;
    definition.lowerAngle = lower_angle;
    definition.upperAngle = upper_angle;
    definition.enableMotor = enable_motor;
    definition.maxMotorTorque = max_motor_torque;
    definition.motorSpeed = motor_speed;
    definition.collideConnected = collide_connected;
    return b2StoreJointId(b2CreateRevoluteJoint(b2LoadWorldId(world), &definition));
}
uint64_t gp_prismatic_joint(uint32_t world, uint64_t a, uint64_t b, float ax, float ay, float bx, float by,
                            float axis_x, float axis_y, bool enable_limit, float lower_translation,
                            float upper_translation, bool enable_motor, float max_motor_force,
                            float motor_speed, bool collide_connected) {
    b2PrismaticJointDef definition = b2DefaultPrismaticJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.localAnchorA = (b2Vec2){ax, ay};
    definition.localAnchorB = (b2Vec2){bx, by};
    definition.localAxisA = b2Normalize((b2Vec2){axis_x, axis_y});
    definition.enableLimit = enable_limit;
    definition.lowerTranslation = lower_translation;
    definition.upperTranslation = upper_translation;
    definition.enableMotor = enable_motor;
    definition.maxMotorForce = max_motor_force;
    definition.motorSpeed = motor_speed;
    definition.collideConnected = collide_connected;
    return b2StoreJointId(b2CreatePrismaticJoint(b2LoadWorldId(world), &definition));
}
uint64_t gp_weld_joint(uint32_t world, uint64_t a, uint64_t b, float ax, float ay, float bx, float by,
                       float linear_hertz, float angular_hertz, float linear_damping, float angular_damping,
                       bool collide_connected) {
    b2WeldJointDef definition = b2DefaultWeldJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.localAnchorA = (b2Vec2){ax, ay};
    definition.localAnchorB = (b2Vec2){bx, by};
    definition.linearHertz = linear_hertz;
    definition.angularHertz = angular_hertz;
    definition.linearDampingRatio = linear_damping;
    definition.angularDampingRatio = angular_damping;
    definition.collideConnected = collide_connected;
    return b2StoreJointId(b2CreateWeldJoint(b2LoadWorldId(world), &definition));
}
uint64_t gp_wheel_joint(uint32_t world, uint64_t a, uint64_t b, float ax, float ay, float bx, float by,
                        float axis_x, float axis_y, bool enable_spring, float hertz, float damping,
                        bool enable_limit, float lower_translation, float upper_translation,
                        bool enable_motor, float max_motor_torque, float motor_speed, bool collide_connected) {
    b2WheelJointDef definition = b2DefaultWheelJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.localAnchorA = (b2Vec2){ax, ay};
    definition.localAnchorB = (b2Vec2){bx, by};
    definition.localAxisA = b2Normalize((b2Vec2){axis_x, axis_y});
    definition.enableSpring = enable_spring;
    definition.hertz = hertz;
    definition.dampingRatio = damping;
    definition.enableLimit = enable_limit;
    definition.lowerTranslation = lower_translation;
    definition.upperTranslation = upper_translation;
    definition.enableMotor = enable_motor;
    definition.maxMotorTorque = max_motor_torque;
    definition.motorSpeed = motor_speed;
    definition.collideConnected = collide_connected;
    return b2StoreJointId(b2CreateWheelJoint(b2LoadWorldId(world), &definition));
}
uint64_t gp_motor_joint(uint32_t world, uint64_t a, uint64_t b, float offset_x, float offset_y,
                        float angular_offset, float max_force, float max_torque, float correction_factor,
                        bool collide_connected) {
    b2MotorJointDef definition = b2DefaultMotorJointDef();
    definition.bodyIdA = b2LoadBodyId(a);
    definition.bodyIdB = b2LoadBodyId(b);
    definition.linearOffset = (b2Vec2){offset_x, offset_y};
    definition.angularOffset = angular_offset;
    definition.maxForce = max_force;
    definition.maxTorque = max_torque;
    definition.correctionFactor = correction_factor;
    definition.collideConnected = collide_connected;
    return b2StoreJointId(b2CreateMotorJoint(b2LoadWorldId(world), &definition));
}
void gp_destroy_joint(uint64_t joint) {
    b2DestroyJoint(b2LoadJointId(joint));
}
void gp_destroy(uint64_t body) {
    b2DestroyBody(b2LoadBodyId(body));
}
void gp_impulse(uint64_t body, float x, float y) {
    b2Body_ApplyLinearImpulseToCenter(b2LoadBodyId(body), (b2Vec2){x, y}, true);
}
void gp_velocity(uint64_t body, float x, float y) {
    b2Body_SetLinearVelocity(b2LoadBodyId(body), (b2Vec2){x, y});
}
void gp_teleport(uint64_t body, float x, float y, float angle) {
    b2Body_SetTransform(b2LoadBodyId(body), (b2Vec2){x, y}, b2MakeRot(angle));
}
void gp_pose(uint64_t body, float* values) {
    b2BodyId id = b2LoadBodyId(body);
    b2Transform transform = b2Body_GetTransform(id);
    b2Vec2 velocity = b2Body_GetLinearVelocity(id);
    values[0] = transform.p.x;
    values[1] = transform.p.y;
    values[2] = b2Rot_GetAngle(transform.q);
    values[3] = velocity.x;
    values[4] = velocity.y;
}
void gp_step(uint32_t world, float seconds, int32_t substeps) {
    b2World_Step(b2LoadWorldId(world), seconds, substeps);
}
int32_t gp_contacts(uint32_t world, bool ending, bool sensor) {
    if (sensor) {
        b2SensorEvents events = b2World_GetSensorEvents(b2LoadWorldId(world));
        return ending ? events.endCount : events.beginCount;
    }
    b2ContactEvents events = b2World_GetContactEvents(b2LoadWorldId(world));
    return ending ? events.endCount : events.beginCount;
}
void gp_contact(uint32_t world, bool ending, bool sensor, int32_t index, uint64_t* shapes) {
    if (sensor) {
        b2SensorEvents events = b2World_GetSensorEvents(b2LoadWorldId(world));
        if (ending) {
            shapes[0] = b2StoreShapeId(events.endEvents[index].sensorShapeId);
            shapes[1] = b2StoreShapeId(events.endEvents[index].visitorShapeId);
        } else {
            shapes[0] = b2StoreShapeId(events.beginEvents[index].sensorShapeId);
            shapes[1] = b2StoreShapeId(events.beginEvents[index].visitorShapeId);
        }
        return;
    }
    b2ContactEvents events = b2World_GetContactEvents(b2LoadWorldId(world));
    if (ending) {
        shapes[0] = b2StoreShapeId(events.endEvents[index].shapeIdA);
        shapes[1] = b2StoreShapeId(events.endEvents[index].shapeIdB);
    } else {
        shapes[0] = b2StoreShapeId(events.beginEvents[index].shapeIdA);
        shapes[1] = b2StoreShapeId(events.beginEvents[index].shapeIdB);
    }
}

/* Queries. Sensors are skipped and an optional body is excluded. */
typedef struct {
    uint64_t exclude;
    uint64_t shape;
    float point[2];
    float normal[2];
    float fraction;
    bool hit;
} gp_cast_context;

static float gp_cast_closest(b2ShapeId shape, b2Vec2 point, b2Vec2 normal, float fraction, void* data) {
    gp_cast_context* context = (gp_cast_context*)data;
    if (b2Shape_IsSensor(shape)) return -1.0f;
    if (context->exclude != 0 && b2StoreBodyId(b2Shape_GetBody(shape)) == context->exclude) return -1.0f;
    context->shape = b2StoreShapeId(shape);
    context->point[0] = point.x;
    context->point[1] = point.y;
    context->normal[0] = normal.x;
    context->normal[1] = normal.y;
    context->fraction = fraction;
    context->hit = true;
    return fraction;
}

static b2QueryFilter gp_filter(uint64_t category, uint64_t mask) {
    b2QueryFilter filter = {category, mask};
    return filter;
}

/* out: shape id; values: point x/y, normal x/y, fraction. */
bool gp_raycast(uint32_t world, float x, float y, float tx, float ty, uint64_t category, uint64_t mask, uint64_t exclude,
                uint64_t* shape, float* values) {
    gp_cast_context context = {exclude, 0, {0, 0}, {0, 0}, 1.0f, false};
    b2World_CastRay(b2LoadWorldId(world), (b2Vec2){x, y}, (b2Vec2){tx, ty}, gp_filter(category, mask), gp_cast_closest, &context);
    if (!context.hit) return false;
    *shape = context.shape;
    values[0] = context.point[0];
    values[1] = context.point[1];
    values[2] = context.normal[0];
    values[3] = context.normal[1];
    values[4] = context.fraction;
    return true;
}

/* Points are world-space proxy vertices (1 to B2_MAX_POLYGON_VERTICES) inflated by radius. */
bool gp_shapecast(uint32_t world, const float* points, int32_t count, float radius, float tx, float ty, uint64_t category,
                  uint64_t mask, uint64_t exclude, uint64_t* shape, float* values) {
    if (count < 1 || count > B2_MAX_POLYGON_VERTICES) return false;
    b2Vec2 vertices[B2_MAX_POLYGON_VERTICES];
    for (int32_t i = 0; i < count; ++i) vertices[i] = (b2Vec2){points[i * 2], points[i * 2 + 1]};
    b2ShapeProxy proxy = b2MakeProxy(vertices, count, radius);
    gp_cast_context context = {exclude, 0, {0, 0}, {0, 0}, 1.0f, false};
    b2World_CastShape(b2LoadWorldId(world), &proxy, (b2Vec2){tx, ty}, gp_filter(category, mask), gp_cast_closest, &context);
    if (!context.hit) return false;
    *shape = context.shape;
    values[0] = context.point[0];
    values[1] = context.point[1];
    values[2] = context.normal[0];
    values[3] = context.normal[1];
    values[4] = context.fraction;
    return true;
}

typedef struct {
    uint64_t* shapes;
    int32_t capacity;
    int32_t count;
} gp_overlap_context;

static bool gp_overlap_collect(b2ShapeId shape, void* data) {
    gp_overlap_context* context = (gp_overlap_context*)data;
    if (b2Shape_IsSensor(shape)) return true;
    if (context->count < context->capacity) context->shapes[context->count] = b2StoreShapeId(shape);
    context->count += 1;
    return true;
}

/* Writes up to capacity overlapping shape ids and returns the total number found. */
int32_t gp_overlap(uint32_t world, const float* points, int32_t count, float radius, uint64_t category, uint64_t mask,
                   uint64_t* shapes, int32_t capacity) {
    if (count < 1 || count > B2_MAX_POLYGON_VERTICES) return 0;
    b2Vec2 vertices[B2_MAX_POLYGON_VERTICES];
    for (int32_t i = 0; i < count; ++i) vertices[i] = (b2Vec2){points[i * 2], points[i * 2 + 1]};
    b2ShapeProxy proxy = b2MakeProxy(vertices, count, radius);
    gp_overlap_context context = {shapes, capacity, 0};
    b2World_OverlapShape(b2LoadWorldId(world), &proxy, gp_filter(category, mask), gp_overlap_collect, &context);
    return context.count;
}
