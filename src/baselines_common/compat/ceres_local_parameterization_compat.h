// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Force-included (-include) into the algorithms that are written against ceres::LocalParameterization
// (VINS-RGBD, OpenVINS' initializer). Ceres 2.2 removed that class in favour of ceres::Manifold. For Ceres >= 2.2
// it is put back here as a thin layer over Manifold, the way Ceres 2.1 itself bridged the two internally
// (internal::ManifoldAdapter). For older Ceres versions this header declares nothing.

#ifndef CYC_CERES_LOCAL_PARAMETERIZATION_COMPAT_H_
#define CYC_CERES_LOCAL_PARAMETERIZATION_COMPAT_H_

#ifdef __cplusplus

#include <ceres/version.h>

#if (CERES_VERSION_MAJOR > 2) || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 2)

#include <ceres/manifold.h>

namespace ceres
{
    class LocalParameterization : public Manifold
    {
    public:
        ~LocalParameterization() override {}

        // The interface of the removed class. Plus() has the same signature in Manifold and stays pure virtual.
        virtual bool ComputeJacobian(const double* x, double* jacobian) const = 0;
        virtual int  GlobalSize() const = 0;
        virtual int  LocalSize() const = 0;

        // Manifold, in terms of the above
        int  AmbientSize() const override { return GlobalSize(); }
        int  TangentSize() const override { return LocalSize(); }
        bool PlusJacobian(const double* x, double* jacobian) const override { return ComputeJacobian(x, jacobian); }

        // Not used by the trust region solver; a LocalParameterization never had them
        bool Minus(const double*, const double*, double*) const override { return false; }
        bool MinusJacobian(const double*, double*) const override { return false; }
    };

    // [w, x, y, z] quaternion, as the removed class of the same name
    class QuaternionParameterization : public LocalParameterization
    {
    public:
        bool Plus(const double* x, const double* delta, double* x_plus_delta) const override { return m_Manifold.Plus(x, delta, x_plus_delta); }
        bool ComputeJacobian(const double* x, double* jacobian) const override { return m_Manifold.PlusJacobian(x, jacobian); }
        int  GlobalSize() const override { return 4; }
        int  LocalSize() const override { return 3; }

    private:
        QuaternionManifold m_Manifold;
    };
}

#endif // Ceres >= 2.2

#endif // __cplusplus

#endif // CYC_CERES_LOCAL_PARAMETERIZATION_COMPAT_H_
