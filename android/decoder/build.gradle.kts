// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

// Plain Kotlin, no Android: the decoder is tested on a desktop JVM.
plugins { kotlin("jvm") }

fun JavaExec.testProgram(main: String) {
    group = "verification"
    classpath = sourceSets["test"].runtimeClasspath
    mainClass.set(main)
}

val vectors = tasks.register<JavaExec>("vectors") {
    description = "Fixed test vectors from telemetry-framing.md."
    testProgram("telemetry.VectorsKt")
}

// Files come from crosscheck.py; build.ps1 runs both.
tasks.register<JavaExec>("crosscheck") {
    description = "Compare with the Python decoder on a generated stream."
    testProgram("telemetry.CrosscheckKt")
    val dir = layout.buildDirectory.dir("crosscheck").get().asFile
    args(File(dir, "stream.bin").path, File(dir, "expected.txt").path)
}

// The tests are plain programs, not JUnit, so the stock task finds none.
tasks.test { failOnNoDiscoveredTests = false }
tasks.named("check") { dependsOn(vectors) }
