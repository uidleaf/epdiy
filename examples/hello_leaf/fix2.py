import os

with open("sdkconfig.defaults", "a", encoding="utf-8") as f:
    f.write("\nCONFIG_ESPTOOLPY_FLASHSIZE_4MB=y\nCONFIG_ESPTOOLPY_FLASHSIZE=\"4MB\"\n")

if os.path.exists("sdkconfig"):
    os.remove("sdkconfig")
