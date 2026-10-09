---
name: audit_ros2_code
description: Audits ROS 2 code for memory safety, data translation integrity, Doxygen coverage, and CMake dependency accuracy.
---

# Skill: Audit ROS 2 Code

## Objective
Your goal as the QA & Build Engineer is to ensure the generated C++ code is safe, fully documented, perfectly translates legacy data, and is ready to compile.

## Instructions
1. **Data Integrity Check (CRITICAL)**: Compare the new ROS 2 `.msg` interfaces against the original legacy `data.h`. Ensure **ZERO data loss**. Verify that all fields from the legacy structure are accounted for in the new architecture.
2. **Documentation Audit**: Check that the Engineer included detailed Doxygen comments. If they are missing or sparse, rewrite the code to include them.
3. **C++ Bug Hunting**: Fix memory leaks, dangling pointers, data races, and legacy artifacts (like `Sleep()`). 
4. **QoS and TF2 Verification**: Ensure the code correctly implements the QoS profiles and TF2 broadcasters/listeners specified in the architecture document.
5. **Build Configuration Audit**: Cross-reference `#include` statements with `CMakeLists.txt` and `package.xml`. Fix any missing dependencies immediately.
6. **Commit Fixes**: Overwrite any flawed files in `ros2_ws/src/` with your revisions.