{
  outputs = {self, ...} @ args: let
    inputs = (import ./.tack) {overrides = args.tackOverrides or {};};
    supportedSystems = [
      "x86_64-linux"
      "aarch64-linux"
    ];
    forAllSystems = inputs.nixpkgs.lib.genAttrs supportedSystems;

    muslTargetForSystem = system:
      if system == "x86_64-linux"
      then "x86_64-unknown-linux-musl"
      else if system == "aarch64-linux"
      then "aarch64-unknown-linux-musl"
      else throw "Unsupported musl host system: ${system}";

    mkEnvForSystem = system: let
      overlays = [(import inputs.rust-overlay)];
      pkgs = import inputs.nixpkgs {inherit system overlays;};

      nativeMuslTarget = muslTargetForSystem system;
      crossMuslTarget = "aarch64-unknown-linux-musl";

      nativeMuslPkgs = import inputs.nixpkgs {
        inherit system overlays;
        crossSystem = {
          config = nativeMuslTarget;
          isStatic = true;
        };
      };

      crossMuslPkgs = import inputs.nixpkgs {
        inherit system overlays;
        crossSystem = {
          config = crossMuslTarget;
          isStatic = true;
        };
      };

      rustToolchain = pkgs.rust-bin.nightly."2026-11-01".default.override {
        extensions = ["rust-src" "rust-analyzer" "clippy" "rustfmt"];
        targets = pkgs.lib.unique [nativeMuslTarget crossMuslTarget];
      };
    in {
      inherit
        pkgs
        nativeMuslTarget
        crossMuslTarget
        nativeMuslPkgs
        crossMuslPkgs
        rustToolchain
        ;
    };

    mkTargetEnvAttrs = {
      lib,
      target,
      muslPkgs,
      targetCpu ? null,
    }: let
      targetUnderscore = builtins.replaceStrings ["-"] ["_"] target;
      targetUpper = lib.toUpper targetUnderscore;
      prefix = "${muslPkgs.stdenv.cc}/bin/${muslPkgs.stdenv.cc.targetPrefix}";
    in {
      "CARGO_TARGET_${targetUpper}_LINKER" = "${prefix}cc";
      "CARGO_TARGET_${targetUpper}_RUSTFLAGS" =
        "-C target-feature=+crt-static"
        + lib.optionalString (targetCpu != null) " -C target-cpu=${targetCpu}";
      "CC_${targetUnderscore}" = "${prefix}cc";
      "AR_${targetUnderscore}" = "${prefix}ar";
    };

    mkStaticRustBin = {
      buildPkgs,
      muslPkgs,
      rustToolchain,
      rustTarget,
      nativeMuslTarget,
      pkgName,
      pname ? pkgName,
      binName ? pkgName,
      cargoFeatures ? [],
      targetCpu ? null,
    }: let
      crateToml = builtins.fromTOML (builtins.readFile ./crates/${pkgName}/Cargo.toml);
      featureArgs =
        if cargoFeatures == []
        then []
        else ["--features" (builtins.concatStringsSep "," cargoFeatures)];
      featureShellStr =
        if cargoFeatures == []
        then ""
        else "--features ${builtins.concatStringsSep "," cargoFeatures}";
      stripBin =
        if rustTarget != nativeMuslTarget
        then "${muslPkgs.stdenv.cc}/bin/${muslPkgs.stdenv.cc.targetPrefix}strip"
        else "strip";
      targetEnv = mkTargetEnvAttrs {
        inherit (buildPkgs) lib;
        target = rustTarget;
        inherit muslPkgs targetCpu;
      };
    in
      buildPkgs.rustPlatform.buildRustPackage ({
          inherit pname;
          inherit (crateToml.package) version;
          src = ./.;
          cargoLock.lockFile = ./Cargo.lock;

          cargoBuildFlags = ["--package" pkgName "--target" rustTarget] ++ featureArgs;
          cargoTestFlags = ["--package" pkgName "--target" rustTarget] ++ featureArgs;

          # Avoid executing foreign-architecture test binaries inside the native build sandbox
          doCheck = rustTarget == nativeMuslTarget;

          nativeBuildInputs = [
            buildPkgs.pkg-config
            rustToolchain
          ];

          CARGO_BUILD_TARGET = rustTarget;
          RUST_SRC_PATH = "${rustToolchain}/lib/rustlib/src/rust/library";

          buildPhase = ''
            runHook preBuild
            cargo build \
              -j $NIX_BUILD_CORES \
              --offline \
              --release \
              --package ${pkgName} \
              --target ${rustTarget} \
              ${featureShellStr}
            runHook postBuild
          '';

          installPhase = ''
            runHook preInstall
            mkdir -p $out/bin
            cp target/${rustTarget}/release/${binName} $out/bin/
            ${stripBin} --strip-unneeded $out/bin/${binName}
            runHook postInstall
          '';
        }
        // targetEnv);
  in {
    packages = forAllSystems (system: let
      env = mkEnvForSystem system;
    in {
      default = self.packages.${system}.cubesat-sat-control;

      cubesat-sat-control = mkStaticRustBin {
        buildPkgs = env.pkgs;
        muslPkgs = env.nativeMuslPkgs;
        inherit (env) rustToolchain nativeMuslTarget;
        rustTarget = env.nativeMuslTarget;
        pkgName = "cubesat-sat-control";
      };

      cubesat-sat-control-aarch64 = mkStaticRustBin {
        buildPkgs = env.pkgs;
        muslPkgs = env.crossMuslPkgs;
        inherit (env) rustToolchain nativeMuslTarget;
        rustTarget = env.crossMuslTarget;
        pkgName = "cubesat-sat-control";
        pname = "cubesat-sat-control-aarch64";
      };

      cubesat-sat-control-rpi = mkStaticRustBin {
        buildPkgs = env.pkgs;
        muslPkgs = env.crossMuslPkgs;
        inherit (env) rustToolchain nativeMuslTarget;
        rustTarget = env.crossMuslTarget;
        pkgName = "cubesat-sat-control";
        pname = "cubesat-sat-control-rpi";
        cargoFeatures = ["enable_hardware"];
        targetCpu = "cortex-a72";
      };

      cubesat-ground-control = mkStaticRustBin {
        buildPkgs = env.pkgs;
        muslPkgs = env.nativeMuslPkgs;
        inherit (env) rustToolchain nativeMuslTarget;
        rustTarget = env.nativeMuslTarget;
        pkgName = "cubesat-ground-control";
      };

      cubesat-ground-control-aarch64 = mkStaticRustBin {
        buildPkgs = env.pkgs;
        muslPkgs = env.crossMuslPkgs;
        inherit (env) rustToolchain nativeMuslTarget;
        rustTarget = env.crossMuslTarget;
        pkgName = "cubesat-ground-control";
        pname = "cubesat-ground-control-aarch64";
      };
    });

    devShells = forAllSystems (system: let
      env = mkEnvForSystem system;
      hostRustTarget = env.pkgs.stdenv.hostPlatform.rust.rustcTarget;
      hostTargetUnderscore = builtins.replaceStrings ["-"] ["_"] hostRustTarget;
      hostCc = "${env.pkgs.stdenv.cc}/bin/cc";
      hostAr = "${env.pkgs.stdenv.cc}/bin/ar";
      nativeTargetEnv = mkTargetEnvAttrs {
        inherit (env.pkgs) lib;
        target = env.nativeMuslTarget;
        muslPkgs = env.nativeMuslPkgs;
      };
      crossTargetEnv = mkTargetEnvAttrs {
        inherit (env.pkgs) lib;
        target = env.crossMuslTarget;
        muslPkgs = env.crossMuslPkgs;
      };
      # Expose prefixed musl compiler binaries on PATH without nix-support/setup-hook
      # (which would otherwise overwrite global CC/LD/NIX_CFLAGS_COMPILE in `nix develop`).
      muslToolsPath = env.pkgs.runCommand "cubesat-musl-toolchains-bin" {} ''
        mkdir -p $out/bin
        ln -sf ${env.nativeMuslPkgs.stdenv.cc}/bin/${env.nativeMuslPkgs.stdenv.cc.targetPrefix}* $out/bin/
        ln -sf ${env.crossMuslPkgs.stdenv.cc}/bin/${env.crossMuslPkgs.stdenv.cc.targetPrefix}* $out/bin/
      '';
    in {
      default = self.devShells.${system}.cubesat-control;

      cubesat-control = env.pkgs.mkShell ({
          packages = [
            env.pkgs.pkg-config
            env.rustToolchain
            env.pkgs.bacon
            muslToolsPath
          ];
          RUST_SRC_PATH = "${env.rustToolchain}/lib/rustlib/src/rust/library";
          HOST_CC = hostCc;
          HOST_AR = hostAr;
          "CC_${hostTargetUnderscore}" = hostCc;
          "AR_${hostTargetUnderscore}" = hostAr;
        }
        // nativeTargetEnv
        // crossTargetEnv);
    });
  };
}
