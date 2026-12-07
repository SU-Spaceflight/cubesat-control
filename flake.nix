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

    mkStaticRustBin = {
      buildPkgs,
      muslPkgs,
      rustToolchain,
      rustTarget,
      pkgName,
      binName ? pkgName,
    }: let
      targetUnderscore = builtins.replaceStrings ["-"] ["_"] rustTarget;
      targetUpper = buildPkgs.lib.toUpper targetUnderscore;
      linkerEnvName = "CARGO_TARGET_${targetUpper}_LINKER";
      rustflagsEnvName = "CARGO_TARGET_${targetUpper}_RUSTFLAGS";
      ccEnvName = "CC_${targetUnderscore}";
      ccBin = "${muslPkgs.stdenv.cc}/bin/${muslPkgs.stdenv.cc.targetPrefix}cc";
      stripBin =
        if rustTarget != buildPkgs.stdenv.hostPlatform.rust.rustcTarget
        then "${muslPkgs.stdenv.cc}/bin/${muslPkgs.stdenv.cc.targetPrefix}strip"
        else "strip";
    in
      buildPkgs.rustPlatform.buildRustPackage {
        pname = pkgName;
        version = "0.1.0";
        src = ./.;
        cargoLock.lockFile = ./Cargo.lock;

        cargoBuildFlags = ["--package" pkgName "--target" rustTarget];
        cargoTestFlags = ["--package" pkgName "--target" rustTarget];

        nativeBuildInputs = [
          buildPkgs.pkg-config
          buildPkgs.cmake
          rustToolchain
        ];

        buildInputs = [
          muslPkgs.openssl
        ];

        CARGO_BUILD_TARGET = rustTarget;
        RUST_SRC_PATH = "${rustToolchain}/lib/rustlib/src/rust/library";

        ${linkerEnvName} = ccBin;
        ${ccEnvName} = ccBin;
        ${rustflagsEnvName} = "-C target-feature=+crt-static";

        preBuild = ''
          unset AWS_LC_SYS_USE_SYSTEM
        '';

        buildPhase = ''
          runHook preBuild
          cargo build \
            -j $NIX_BUILD_CORES \
            --offline \
            --release \
            --package ${pkgName} \
            --target ${rustTarget}
          runHook postBuild
        '';

        installPhase = ''
          runHook preInstall
          mkdir -p $out/bin
          cp target/${rustTarget}/release/${binName} $out/bin/
          ${stripBin} --strip-unneeded $out/bin/${binName}
          runHook postInstall
        '';
      };
  in {
    packages = forAllSystems (system: let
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
      default = self.packages.${system}.cubesat-sat-control;

      cubesat-sat-control = mkStaticRustBin {
        buildPkgs = pkgs;
        muslPkgs = nativeMuslPkgs;
        inherit rustToolchain;
        rustTarget = nativeMuslTarget;
        pkgName = "cubesat-sat-control";
      };

      cubesat-sat-control-aarch64 = mkStaticRustBin {
        buildPkgs = pkgs;
        muslPkgs = crossMuslPkgs;
        inherit rustToolchain;
        rustTarget = crossMuslTarget;
        pkgName = "cubesat-sat-control";
      };

      cubesat-ground-control = mkStaticRustBin {
        buildPkgs = pkgs;
        muslPkgs = nativeMuslPkgs;
        inherit rustToolchain;
        rustTarget = nativeMuslTarget;
        pkgName = "cubesat-ground-control";
      };
    });

    devShells = forAllSystems (system: let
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

      rustToolchain = pkgs.rust-bin.nightly.latest.default.override {
        extensions = ["rust-src" "rust-analyzer" "clippy" "rustfmt"];
        targets = pkgs.lib.unique [nativeMuslTarget crossMuslTarget];
      };

      mkLinkerEnv = target:
        "CARGO_TARGET_"
        + pkgs.lib.toUpper (builtins.replaceStrings ["-"] ["_"] target)
        + "_LINKER";
    in {
      default = self.devShells.${system}.cubesat-control;

      cubesat-control = pkgs.mkShell {
        inputsFrom = [self.packages.${system}.cubesat-sat-control];
        packages = [
          rustToolchain
          pkgs.bacon
          nativeMuslPkgs.stdenv.cc
          crossMuslPkgs.stdenv.cc
        ];
        RUST_SRC_PATH = "${rustToolchain}/lib/rustlib/src/rust/library";
        ${mkLinkerEnv nativeMuslTarget} = "${nativeMuslPkgs.stdenv.cc}/bin/${nativeMuslPkgs.stdenv.cc.targetPrefix}cc";
        ${mkLinkerEnv crossMuslTarget} = "${crossMuslPkgs.stdenv.cc}/bin/${crossMuslPkgs.stdenv.cc.targetPrefix}cc";
        shellHook = ''
          unset AWS_LC_SYS_USE_SYSTEM
        '';
      };
    });
  };
}
