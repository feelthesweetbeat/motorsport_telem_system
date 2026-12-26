// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

plugins { id("com.android.application") }

android {
    namespace = "org.tslmotorsport.btDash"
    compileSdk = 37
    buildToolsVersion = "36.0.0"
    defaultConfig {
        applicationId = "org.tslmotorsport.btDash"   // permanent: a new id is a new app
        minSdk = 26
        targetSdk = 37
        versionCode = 11
        versionName = "0.12"
    }
    lint { abortOnError = true }
}

dependencies { implementation(project(":decoder")) }
