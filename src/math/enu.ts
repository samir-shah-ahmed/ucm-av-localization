/**
 * Local east-north-up frame for the UC Merced snapshot.
 * Equirectangular about a fixed origin. Campus-scale error is centimeters.
 *
 * x = east meters, y = north meters, z unused (the cart is planar).
 */
export const ORIGIN_LAT = 37.366
export const ORIGIN_LON = -120.424

const EARTH_RADIUS_M = 6378137

const COS_LAT = Math.cos((ORIGIN_LAT * Math.PI) / 180)
const DEG = Math.PI / 180

export function lonLatToEnu(lon: number, lat: number): { x: number; y: number } {
  return {
    x: (lon - ORIGIN_LON) * DEG * EARTH_RADIUS_M * COS_LAT,
    y: (lat - ORIGIN_LAT) * DEG * EARTH_RADIUS_M,
  }
}

export function enuToLonLat(x: number, y: number): { lon: number; lat: number } {
  return {
    lon: ORIGIN_LON + x / (EARTH_RADIUS_M * COS_LAT * DEG),
    lat: ORIGIN_LAT + y / (EARTH_RADIUS_M * DEG),
  }
}

/** Dry-air approximation, m/s. 20 °C → about 343.4 m/s. */
export function speedOfSound(tempC: number): number {
  return 331.3 + 0.606 * tempC
}
