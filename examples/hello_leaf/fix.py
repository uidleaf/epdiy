import os
with open("sdkconfig.defaults", "a", encoding="utf-8") as f:
    f.write("\nCONFIG_PARTITION_TABLE_CUSTOM=y\nCONFIG_PARTITION_TABLE_CUSTOM_FILENAME=\"partitions.csv\"\n")

if os.path.exists("sdkconfig"):
    os.remove("sdkconfig")
