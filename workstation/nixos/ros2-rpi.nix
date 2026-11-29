{ pkgs, ... }:

{
  # 1. Local network hostname resolution for rpi5 (mDNS + static /etc/hosts entry for ZTE routers)
  services.avahi = {
    enable = true;
    nssmdns4 = true;
  };
  networking.hosts = {
    "192.168.1.106" = [ "rpi5" ];
  };

  # 2. Firewall – allow ROS 2 DDS (UDP/multicast) traffic on the wired LAN interface
  networking.firewall.trustedInterfaces = [ "enp3s0" ];

  # 3. Podman + NVIDIA container toolkit for Distrobox (hardware-accelerated RViz2)
  virtualisation.containers.enable = true;
  virtualisation.podman = {
    enable = true;
    defaultNetwork.settings.dns_enabled = true;
  };
  hardware.nvidia-container-toolkit.enable = true;

  # SubUID/SubGID ranges managed natively by NixOS (persists across nixos-rebuild & flake updates)
  users.users.rem = {
    subUidRanges = [
      { startUid = 100000; count = 65536; }
    ];
    subGidRanges = [
      { startGid = 100000; count = 65536; }
    ];
  };

  # 4. Tools: Distrobox (ROS 2), rsync (code deploy to RPi5), rpi-imager (SD flashing), TigerVNC/Remmina (VNC/RDP)
  environment.systemPackages = with pkgs; [
    distrobox
    rsync
    rpi-imager
    tigervnc
    remmina
  ];
}
