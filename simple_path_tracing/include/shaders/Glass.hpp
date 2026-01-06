#pragma once
#ifndef __GLASS_HPP__
#define __GLASS_HPP__

#include "Shader.hpp"

namespace SimplePathTracer
{
    
    class Glass : public Shader
    {
    public:
        Glass(Material& material, vector<Texture>& textures);

        Scattered shade(const Ray& ray, const Vec3& hitPoint, const Vec3& normal) const override;

    private:
        float ior = 1.5f;
        Vec3 transmittance{1, 1, 1};
    };
}

#endif
