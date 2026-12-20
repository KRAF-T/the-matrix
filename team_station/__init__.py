"""Team station ("moteur de calcul central"): off-board computer with the team's fixed cameras and a radio link.

It sees the table through the fixed cameras only (central mast, lateral, optional supports), estimates where the
robots are, chooses one prepared path per PAMI and sends it by radio.  It never receives ground truth.
"""
