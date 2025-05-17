{
  description = "ROS2 + OpenCV + GTK dev environment";

  inputs = {
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    nixpkgs.follows = "nix-ros-overlay/nixpkgs";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, nix-ros-overlay, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ nix-ros-overlay.overlays.default ];
        };

        # Custom OpenCV build with GTK
        opencvWithGtk = pkgs.opencv.override {
          enableGtk2 = true;           # Change to enableGtk3 if desired
          enableGStreamer = true;
          enableFfmpeg = true;
        };
      in {
        devShells.default = pkgs.mkShell {
          name = "ROS2 + OpenCV + GTK Dev Shell";

          packages = [
            pkgs.gcc
            pkgs.cmake
            pkgs.pkg-config
            pkgs.colcon
            pkgs.gtk2              # Or pkgs.gtk3 if you use GTK3
            opencvWithGtk
            (with pkgs.rosPackages.jazzy; buildEnv {
              paths = [ 
                  desktop
                  ament-cmake-core
                  ament-cmake
                  rclcpp
                  std-msgs
                  image-transport
                  compressed-image-transport
                  cv-bridge
                  rqt-gui
              ];
            })
          ];

          shellHook = ''
            export ROS_DOMAIN_ID=0
            echo "Dev shell with ROS2 + OpenCV + GTK ready."
          '';
        };
      });

  nixConfig = {
    extra-substituters = [ "https://ros.cachix.org" ];
    extra-trusted-public-keys = [ "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo=" ];
  };
}

