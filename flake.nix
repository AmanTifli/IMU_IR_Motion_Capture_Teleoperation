{
  description = "ROS2 + OpenCV (with GTK) Dev Environment";

  inputs = {
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    nixpkgs.follows = "nix-ros-overlay/nixpkgs";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, nix-ros-overlay, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        # Define our overlay to force ROS packages to use the GTK-enabled OpenCV
        opencvOverlay = final: prev: {
          opencv = prev.opencv.override {
            enableGtk2 = true;
            enableFfmpeg = true;
            enableGStreamer = true;
          };
        };

        pkgs = import nixpkgs {
          inherit system;
          overlays = [
            nix-ros-overlay.overlays.default
            opencvOverlay
          ];
        };

        rosPackages = pkgs.rosPackages.jazzy;
      in {
        devShells.default = pkgs.mkShell {
          name = "ros2-opencv-gtk";

          packages = [
            pkgs.gst_all_1.gstreamer
            pkgs.gst_all_1.gst-plugins-base
            pkgs.gst_all_1.gst-plugins-good
            pkgs.gst_all_1.gst-plugins-bad
            pkgs.gst_all_1.gst-plugins-ugly
            pkgs.gst_all_1.gst-libav
            pkgs.gcc
            pkgs.cmake
            pkgs.pkg-config
            pkgs.gtk2  # or gtk3 if your override uses it
            pkgs.vcstool
            pkgs.colcon
            (pkgs.python3.withPackages (ps: with ps; [
                pandas
                matplotlib
            ]))
            rosPackages.desktop
            rosPackages.ament-cmake
            rosPackages.ament-cmake-core
            rosPackages.rclcpp
            rosPackages.std-msgs
            rosPackages.image-transport
            rosPackages.compressed-image-transport
            rosPackages.rqt-gui
            rosPackages.cv-bridge
            rosPackages.moveit
            rosPackages.controller-interface
            rosPackages.octomap
            rosPackages.ros-testing
            rosPackages.pluginlib
          ];

          shellHook = ''
            export ROS_DOMAIN_ID=0
            # Source ROS2 setup files
            source ${rosPackages.desktop}/setup.zsh
            echo "===== Dev shell with ROS2 + OpenCV (GTK-enabled) ready! ====="
          '';
        };
      });

  nixConfig = {
    extra-substituters = [ "https://ros.cachix.org" ];
    extra-trusted-public-keys = [ "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo=" ];
  };
}

