# Getting started

Open the `Le-Petite-Fromage` repository root (the folder containing `build.gradle`) in WPILib VS Code with the WPILib 2026 Java 17 toolchain. Team number is 9924.

The Xbox controller on USB 0 uses left Y to drive and right X to turn. Follow the README exercise to add mechanism bindings and select manual drive output. Start with the intake physically home at +90 degrees. CAN 1/2 drive, 3 indexer, 5 pivot, 6 intake, 7 shooter.

Run `./gradlew.bat build`, `./gradlew.bat simulateJava`, or `./gradlew.bat deploy`. On Linux/macOS use `./gradlew`.
