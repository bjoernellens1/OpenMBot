include("$(PORT_DIR)/boards/manifest.py")
freeze("$(PORT_DIR)/modules", "espnow.py")
freeze("../../openmbot", ("connected.py", "connected_board.py"))
