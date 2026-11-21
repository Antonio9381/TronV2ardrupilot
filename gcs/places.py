"""Finding places with Google Maps, so "fly to the nearest park" becomes a GPS point.

One function: find_place("park", lat, lon) -> the closest matches, nearest first, each with its
name, address, GPS point, and how far it is from the drone and from home.

It only looks things up. It never moves the drone: the LLM reads the result, asks the person,
and then uses goto or orbit with the GPS point.

Uses Google's Places API (the same one as the TRON Fly app). Needs GOOGLE_PLACES_KEY in gcs/.env.
"""
import json, urllib.request
from commands_setup import home, metres_between, done, failed

FIELDS = "places.displayName,places.location,places.formattedAddress,places.primaryTypeDisplayName"


def find_place(query, lat, lon, key, count=1, limit_m=100):
    """Search Google Maps for query ("park", "airport", "lake", "Bondi Beach") near this point.

    count is how many to return: 1 for "the nearest", up to 3 when the person wants options to pick from.
    limit_m is how far from home the drone may fly: each place says whether it is inside that.
    """
    if not key:
        return failed("no GOOGLE_PLACES_KEY in gcs/.env")
    question = {"textQuery": query, "pageSize": 5, "rankPreference": "DISTANCE", "regionCode": "AU",
                "locationBias": {"circle": {"center": {"latitude": lat, "longitude": lon}, "radius": 20000}}}
    ask = urllib.request.Request("https://places.googleapis.com/v1/places:searchText",
                                 data=json.dumps(question).encode(),
                                 headers={"Content-Type": "application/json", "X-Goog-Api-Key": key,
                                          "X-Goog-FieldMask": FIELDS})
    try:
        found = json.loads(urllib.request.urlopen(ask, timeout=10).read()).get("places", [])
    except Exception as error:
        return failed(f"Google Maps did not answer: {error}")

    home_lat, home_lon = home()
    places = []
    for place in found:
        at = place.get("location", {})
        if "latitude" not in at:
            continue
        from_home = metres_between(home_lat, home_lon, at["latitude"], at["longitude"])
        places.append({
            "name": place.get("displayName", {}).get("text", "?"),
            "kind": place.get("primaryTypeDisplayName", {}).get("text", ""),
            "address": place.get("formattedAddress", ""),
            "lat": round(at["latitude"], 7),
            "lon": round(at["longitude"], 7),
            "metres_from_drone": round(metres_between(lat, lon, at["latitude"], at["longitude"])),
            "metres_from_home": round(from_home),
            "inside_flight_limit": from_home <= limit_m,
        })
    places.sort(key=lambda p: p["metres_from_drone"])
    if not places:
        return failed(f"Google Maps found nothing for '{query}' nearby")
    places = places[:max(1, min(3, int(count)))]
    for number, place in enumerate(places, 1):
        place["option"] = number                    # the number shown on the person's map
    names = ", ".join(f"{p['name']} {p['metres_from_drone']} m" for p in places)
    return {**done(f"nearest first, shown on the person's map: {names}"), "places": places, "flight_limit_m": limit_m}
