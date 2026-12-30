#pragma once
#include "lab/scientific_digest.hpp"

namespace lab {

struct ConformalCfdMesh;
void append_science(ScientificDigest &, const ConformalCfdMesh &);
struct ConformalFeaMesh;
void append_science(ScientificDigest &, const ConformalFeaMesh &);
struct ViscousCfdConfig;
void append_science(ScientificDigest &, const ViscousCfdConfig &);
struct ViscousCfdResult;
void append_science(ScientificDigest &, const ViscousCfdResult &);
struct NonlinearFeaConfig;
void append_science(ScientificDigest &, const NonlinearFeaConfig &);
struct NonlinearFeaResult;
void append_science(ScientificDigest &, const NonlinearFeaResult &);
struct ConformalCfdSolveResult;
void append_science(ScientificDigest &, const ConformalCfdSolveResult &);
struct UnstructuredCompRansConfig;
void append_science(ScientificDigest &, const UnstructuredCompRansConfig &);
struct UnstructuredCompRansResult;
struct RansTransientSample;
void append_science(ScientificDigest &, const RansTransientSample &);
void append_science(ScientificDigest &, const UnstructuredCompRansResult &);
struct ConformalFeaLoadConfig;
void append_science(ScientificDigest &, const ConformalFeaLoadConfig &);
struct ArbitraryMeshFeaResult;
void append_science(ScientificDigest &, const ArbitraryMeshFeaResult &);
struct SurfaceIntegrityReport;
void append_science(ScientificDigest &, const SurfaceIntegrityReport &);
struct UnstructuredCell;
void append_science(ScientificDigest &, const UnstructuredCell &);
struct UnstructuredFace;
void append_science(ScientificDigest &, const UnstructuredFace &);
struct RotorActuatorDisk;
void append_science(ScientificDigest &, const RotorActuatorDisk &);
struct ContinuityStageNorm;
void append_science(ScientificDigest &, const ContinuityStageNorm &);
struct ControlVolumeForceReport;
void append_science(ScientificDigest &, const ControlVolumeForceReport &);
struct ViscousClampCounts;
void append_science(ScientificDigest &, const ViscousClampCounts &);
struct ViscousIterDiag;
void append_science(ScientificDigest &, const ViscousIterDiag &);
struct ViscousSliceCell;
void append_science(ScientificDigest &, const ViscousSliceCell &);
struct SolidRegionMaterialSpec;
void append_science(ScientificDigest &, const SolidRegionMaterialSpec &);
struct CfdLoadProvenance;
void append_science(ScientificDigest &, const CfdLoadProvenance &);
struct StructuralPrescribedDof;
void append_science(ScientificDigest &, const StructuralPrescribedDof &);
struct CompositePlySpec;
void append_science(ScientificDigest &, const CompositePlySpec &);
struct StructuralEquilibriumReport;
void append_science(ScientificDigest &, const StructuralEquilibriumReport &);
struct PlyFailureSummary;
void append_science(ScientificDigest &, const PlyFailureSummary &);
struct RansClampCounts;
void append_science(ScientificDigest &, const RansClampCounts &);
struct RansCorrectionBreakdown;
void append_science(ScientificDigest &, const RansCorrectionBreakdown &);
struct LiveRansProgress;
void append_science(ScientificDigest &, const LiveRansProgress &);
struct ControlVolumeBox;
void append_science(ScientificDigest &, const ControlVolumeBox &);
struct VariableCorrectionStats;
void append_science(ScientificDigest &, const VariableCorrectionStats &);

template<class T>
std::string solver_digest(const char *schema, const T &data) {
    ScientificDigest d(schema);
    d.field("data", data);
    return d.finish();
}

} // namespace lab
