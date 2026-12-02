# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
{
  description = "Hephaestus: register-level HAL for Cortex-M and Zynq-7000";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-24.05";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };
      in
      {
        devShells = {
          default = pkgs.mkShell {
            name = "hephaestus";
            packages = with pkgs; [
              gcc-arm-embedded
              cmake
              ninja
              clang
              clang-tools
              gdb
              python3
              git
            ];
            shellHook = ''
              export PS1="[hephaestus] \w $ "
            '';
          };

          arm = pkgs.mkShell {
            name = "hephaestus-arm";
            packages = with pkgs; [
              gcc-arm-embedded
              cmake
              ninja
              python3
            ];
          };
        };
      }
    );
}
