{
  description = "C++ dev environment with OpenCV + GUI support";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };

        # Custom opencv build with gtk support
        opencvWithGtk = pkgs.opencv.override {
          enableGtk2 = true; # or enableGtk3 if needed
          enableGStreamer = true; # optional: for video file support
          enableFfmpeg = true;    # optional: for video codec support
        };
      in {
        devShells.default = pkgs.mkShell {
          packages = [
            pkgs.gcc
            pkgs.cmake
            pkgs.pkg-config
            pkgs.gtk2
            opencvWithGtk
          ];

          shellHook = ''
            echo "Dev shell for C++ OpenCV (with GTK GUI) ready."
          '';
        };
      }
    );
}

