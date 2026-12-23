from importlib.metadata import entry_points

eps = entry_points(group="console_scripts")
main_func = [ep for ep in eps if ep.name == "lerobot-train"][0].load()

if __name__ == "__main__":
    main_func()