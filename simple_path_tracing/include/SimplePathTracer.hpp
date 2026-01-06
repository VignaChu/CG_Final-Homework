#pragma once
#ifndef __SIMPLE_PATH_TRACER_HPP__
#define __SIMPLE_PATH_TRACER_HPP__

#include "scene/Scene.hpp"
#include "Ray.hpp"
#include "Camera.hpp"
#include "intersections/HitRecord.hpp"

#include "shaders/ShaderCreator.hpp"

#include <tuple>
#include <vector>
#include <optional>
#include <algorithm>
#include <limits>

namespace SimplePathTracer
{
    using namespace NRenderer;
    using namespace std;

    /**
     * ��·��׷����Ⱦ��
     * ʵ�ֻ������ؿ��巽����·��׷���㷨
     * ֧�ֶ��ּ������Lambertian����
     */
    class SimplePathTracerRenderer
    {
    public:
    private:
        SharedScene spScene;        // ��������ָ��
        Scene& scene;               // ��������

        unsigned int width;         // ͼ�����
        unsigned int height;        // ͼ��߶�
        unsigned int depth;         // ���ݹ����
        unsigned int samples;       // ÿ���ز�����

        using SCam = SimplePathTracer::Camera;
        SCam camera;                // �������

        vector<SharedShader> shaderPrograms;  // ��ɫ�������б�

        // --- BVH accelerator (triangles) ---
        struct AABB
        {
            Vec3 min{ std::numeric_limits<float>::infinity() };
            Vec3 max{ -std::numeric_limits<float>::infinity() };

            void expand(const Vec3& p) {
                min = glm::min(min, p);
                max = glm::max(max, p);
            }
            void expand(const AABB& b) {
                min = glm::min(min, b.min);
                max = glm::max(max, b.max);
            }
        };

        struct BVHNode
        {
            AABB box;
            int left = -1;
            int right = -1;
            int start = 0;
            int count = 0; // leaf when count > 0
            bool isLeaf() const { return count > 0; }
        };

        vector<int> bvhTriIndices;
        vector<BVHNode> bvhNodes;
        bool bvhBuilt = false;

        struct AreaLightHit
        {
            float t = FLOAT_INF;
            Vec3 radiance{0};
            int lightIndex = -1;
        };
        
    public:
        /**
         * ���캯��
         * @param spScene ��������ָ��
         */
        SimplePathTracerRenderer(SharedScene spScene)
            : spScene               (spScene)
            , scene                 (*spScene)
            , camera                (spScene->camera)
        {
            width = scene.renderOption.width;
            height = scene.renderOption.height;
            depth = scene.renderOption.depth;
            samples = scene.renderOption.samplesPerPixel;
        }
        ~SimplePathTracerRenderer() = default;

        using RenderResult = tuple<RGBA*, unsigned int, unsigned int>;  // ��Ⱦ�������
        
        /**
         * ִ����Ⱦ
         * @return ��Ⱦ������������ݡ����ȡ��߶ȣ�
         */
        RenderResult render();
        
        /**
         * �ͷ���Ⱦ����ڴ�
         * @param r ��Ⱦ���
         */
        void release(const RenderResult& r);

    private:
        /**
         * ��Ⱦ���񣨶��̣߳�
         * @param pixels ���ػ�����
         * @param width ͼ�����
         * @param height ͼ��߶�
         * @param off ��ʼƫ��
         * @param step ����
         */
        void renderTask(RGBA* pixels, int width, int height, int off, int step);

        /**
         * GammaУ��
         * @param rgb ԭʼ��ɫ
         * @return У�������ɫ
         */
        RGB gamma(const RGB& rgb);
        
        /**
         * ·��׷��������
         * @param ray ����
         * @param currDepth ��ǰ�ݹ����
         * @return ������ɫ
         */
        RGB trace(const Ray& ray, int currDepth, float prevBsdfPdf);

        RGB background(const Ray& ray);
        
        /**
         * ��������ཻ������
         * @param r ����
         * @return �ཻ��¼
         */
        HitRecord closestHitObject(const Ray& r);
        
        /**
         * ��������ཻ�Ĺ�Դ
         * @param r ����
         * @return �ཻ����ͷ���ǿ��
         */
        optional<AreaLightHit> closestHitLight(const Ray& r);

        // BVH helpers
        void buildTriangleBVH();
        int buildBVHRecursive(int start, int end);
        AABB triangleBounds(int triIndex) const;
        bool intersectAABB(const Ray& ray, const AABB& box, float tMin, float tMax) const;
        HitRecord closestHitTriangleBVH(const Ray& ray, float tMin, float tMax);
    };
}

#endif