# Contributing

Keep work inside this checkout. On the M1 Mac use authoring tools and read-only static checks. ROS commands, builds, simulation and integration testing belong on Ubuntu 24.04 with ROS 2 Jazzy.

Edit tools/components.py for mechanical profiles, tools/robot.py for joints and mass properties, and tools/workshop.py for environment layout. Regenerate the associated checked-in artifacts. For a change to a joint name, include its controller order, semantic group, operator contract and teaching schema implications. Run `python3 tools/static_review.py` and include its actual output or the specific failure in the review.

Describe assumptions, source files changed, operator-visible behaviour and remaining validation in each contribution. Update CHANGELOG.md and the corresponding topic guide. Keep the testing matrix at NOT RUN until an actual run supplies evidence. Retain original assets or document third-party provenance and license before adding them.

The package metadata uses an intentionally non-deliverable maintainer email. Replace it with an authorized project contact before submitting to a package registry.
