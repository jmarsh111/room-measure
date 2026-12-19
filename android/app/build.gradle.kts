plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val runNumber = (System.getenv("GITHUB_RUN_NUMBER") ?: "1").toInt()

android {
    namespace = "com.jmarsh.roommeasure"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.jmarsh.roommeasure"
        minSdk = 26
        targetSdk = 34
        versionCode = runNumber
        versionName = "5.1.$runNumber"
        ndk { abiFilters += listOf("arm64-v8a") }   // modern 64-bit phones only; keeps the download small
    }

    signingConfigs {
        create("rm") {
            storeFile = file("../keystore/roommeasure.jks")
            storePassword = "roommeasure"
            keyAlias = "roommeasure"
            keyPassword = "roommeasure"
        }
    }

    buildTypes {
        getByName("release") {
            isMinifyEnabled = false
            signingConfig = signingConfigs.getByName("rm")
        }
        getByName("debug") {
            signingConfig = signingConfigs.getByName("rm")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }

    lint { abortOnError = false; checkReleaseBuilds = false }
}

dependencies {
    implementation("com.google.ar:core:1.41.0")
    implementation("androidx.webkit:webkit:1.8.0")
    implementation("com.google.mlkit:object-detection:17.0.1")
    implementation("com.google.mlkit:image-labeling:17.0.7")
}
