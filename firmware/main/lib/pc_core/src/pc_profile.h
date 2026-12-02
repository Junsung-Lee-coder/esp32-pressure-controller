// Pure bounded PCP v2 curves: no hardware, heap or I/O.
#pragma once
#include "pc_types.h"
namespace pc {
int knotCountForTravel(int travel_deg);
int knotHour(int start_hour, int dir, int i);
static const float kReductionErrorMm = 5.0f;
struct PreparedProgram {
  uint8_t count = 0;
  float time[kMaxKnots] = {0}, pressure[kMaxKnots] = {0}, tangent[kMaxKnots] = {0};
  float blend = 0;
};
bool validCurve(const ProgramData& p, float target_max);
// Execution/preview content, including clock adapter coherence; filename is separate.
bool validProgramContent(const ProgramData& p, float target_max, const char** reason = nullptr);
bool prepareProgram(const ProgramData& p, PreparedProgram& out);
// Prepare once at start / preview rebuild. Tick searches <=23 intervals.
float sampleProgram(const PreparedProgram& p, float frac);
bool buildKnotProfile(const ProgramMeta& m, ProgramData& out);
// Deterministic linear approximation, continuous Lipschitz error certificate
// <=5 mmH2O or refusal. Never modifies out on failure.
bool buildWave(const ProgramMeta& m, ProgramData& out);
bool validateProgram(const ProgramData& p, float target_max_mmh2o, const char** reason);
bool validName(const char* name);
// Uniform raw record, missing=NaN. Fills private scratch in place. Greedy
// worst-error splitting retains filled endpoints and certifies <=5 mmH2O
// against the entire filled piecewise-linear record, or refuses (out untouched).
bool reduceRecording(float* samples, int n, ProgramData& out, float* max_error);
// Same in-place reducer over Recorder's two owned backing blocks; no copy/allocation.
bool reduceRecording(float* first, float* second, int split, int n,
                     ProgramData& out, float* max_error);
} // namespace pc
