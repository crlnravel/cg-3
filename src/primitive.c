#include "primitive.h"
#include <math.h>

// Ray-sphere intersection
bool sphere_hit(const Sphere* sphere, const Ray* ray, float t_min, float t_max,
                HitRecord* rec) {
    // TODO 1: Hitung vector dari ray origin ke sphere center: oc = ray->origin - sphere->center
    Vec3 oc = vec3_sub(ray->origin, sphere->center);
    
    // TODO 2: Setup persamaan kuadrat at² + bt + c = 0
    float a = vec3_dot(ray->direction, ray->direction);
    float half_b = vec3_dot(oc, ray->direction);
    float c = vec3_dot(oc, oc) - sphere->radius * sphere->radius;
    
    // TODO 3: Hitung discriminant = half_b² - ac
    float discriminant = half_b * half_b - a * c;
    
    // TODO 4: Jika discriminant < 0, tidak ada intersection (return false)
    if (discriminant < 0.0f) {
        return false;
    }
    
    // TODO 5: Hitung kedua root: t = (-half_b ± √discriminant) / a
    float sqrtd = sqrtf(discriminant);
    float root = (-half_b - sqrtd) / a;
    
    // TODO 6: Pilih root terdekat yang berada dalam range [t_min, t_max]
    if (root < t_min || root > t_max) {
        root = (-half_b + sqrtd) / a;
        
        // If second root is also outside range, no valid intersection
        if (root < t_min || root > t_max) {
            return false;
        }
    }
    
    // TODO 7: Isi HitRecord
    // - rec->t = root yang valid
    rec->t = root;
    // - rec->point = ray_at(*ray, rec->t)
    rec->point = ray_at(*ray, rec->t);

    // - rec->front_face = dot(ray->direction, normal) < 0
    Vec3 outward_normal = vec3_div(vec3_sub(rec->point, sphere->center), sphere->radius);
    rec->front_face = vec3_dot(ray->direction, outward_normal) < 0.0f;

    // - rec->normal = normalized(point - center)
    rec->normal = rec->front_face ? outward_normal : vec3_scale(outward_normal, -1.0f);
    
    return true;
}

// Ray-triangle intersection (Möller-Trumbore algorithm)
bool triangle_hit(const Triangle* triangle, const Ray* ray, float t_min, float t_max,
                  HitRecord* rec) {
    const float EPSILON = 0.0000001f;
    
    // TODO 1: Hitung edge vectors: edge1 = v1 - v0, edge2 = v2 - v0
    Vec3 edge1 = vec3_sub(triangle->v1, triangle->v0);
    Vec3 edge2 = vec3_sub(triangle->v2, triangle->v0);
    
    // TODO 2: Hitung h = cross(ray->direction, edge2)
    Vec3 h = vec3_cross(ray->direction, edge2);
    
    // TODO 3: Hitung a = dot(edge1, h)
    float a = vec3_dot(edge1, h);
    
    // TODO 4: Jika |a| < EPSILON, ray parallel dengan triangle (return false)
    if (fabsf(a) < EPSILON) {
        return false;
    }
    
    // TODO 5: Hitung f = 1/a
    float f = 1.0f / a;
    
    // TODO 6: Hitung s = ray->origin - v0
    Vec3 s = vec3_sub(ray->origin, triangle->v0);
    
    // TODO 7: Hitung u = f * dot(s, h)
    float u = f * vec3_dot(s, h);
    
    // TODO 8: Cek jika u < 0 atau u > 1 (di luar triangle)
    if (u < 0.0f || u > 1.0f) {
        return false;
    }
    
    // TODO 9: Hitung q = cross(s, edge1)
    Vec3 q = vec3_cross(s, edge1);
    
    // TODO 10: Hitung v = f * dot(ray->direction, q)
    float v = f * vec3_dot(ray->direction, q);
    
    // TODO 11: Cek jika v < 0 atau u + v > 1 (di luar triangle)
    if (v < 0.0f || u + v > 1.0f) {
        return false;
    }
    
    // TODO 12: Hitung t = f * dot(edge2, q)
    float t = f * vec3_dot(edge2, q);
    
    // TODO 13: Cek jika t dalam range [t_min, t_max]
    if (t < t_min || t > t_max) {
        return false;
    }
    
    // TODO 14: Isi HitRecord dengan t, point, dan normal
    rec->t = t;
    rec->point = ray_at(*ray, rec->t);
    
    Vec3 outward_normal = triangle->normal;
    
    rec->front_face = vec3_dot(ray->direction, outward_normal) < 0.0f;
    rec->normal = rec->front_face ? outward_normal : vec3_scale(outward_normal, -1.0f);
    
    return true;
}

// Generic primitive hit test
bool primitive_hit(const Primitive* prim, const Ray* ray, float t_min, float t_max,
                   HitRecord* rec) {
    bool hit = false;

    switch (prim->type) {
        case PRIMITIVE_SPHERE:
            hit = sphere_hit(&prim->sphere, ray, t_min, t_max, rec);
            break;
        case PRIMITIVE_TRIANGLE:
            hit = triangle_hit(&prim->triangle, ray, t_min, t_max, rec);
            break;
        default:
            return false;
    }

    if (hit) {
        rec->material = &prim->material;
    }

    return hit;
}
